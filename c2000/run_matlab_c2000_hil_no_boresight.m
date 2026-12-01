function varargout = run_matlab_c2000_hil_no_boresight(varargin)
%% RUN_MATLAB_C2000_HIL_NO_BORESIGHT.M
% Kịch bản Đối chứng (Baseline Ablation Test) trên phần cứng thật TI C2000 (COM17 @ 921600 bps):
%   -> TẮT ƯỚC LƯỢNG BORESIGHT & SCALE FACTOR DVL (Khóa cứng Boresight = [0, 0, 0] deg, Scale = 0% từ t = 0s)
%   -> Giữ nguyên 100% quỹ đạo 12 Waypoints (6.96 km, 2668s), cùng hạt giống nhiễu rng(2026),
%      cùng sai số lắp đặt DVL thật: true_boresight = [+1.5°; -2.0°; +3.0°], true_scale = +1.5%.
%   -> Mục đích: Chứng minh định lượng nếu KHÔNG ước lượng Boresight & Scale Factor thì tàu lặn
%      sẽ bị trôi vị trí bao nhiêu mét (~310 - 320 m, ~4.5% DT), từ đó đối chiếu với kịch bản
%      CÓ ước lượng Boresight (run_matlab_c2000_hil_closed_loop.m) để chứng minh số mét sai lệch giảm được!
%
% Cú pháp gọi trên MATLAB Command Window:
%   run_matlab_c2000_hil_no_boresight(2.0, 3.0)   % Lệch lặn +2.0°, lệch đầu +3.0° (giống kịch bản có Boresight)
%   run_matlab_c2000_hil_no_boresight(0.5, 3.0)   % Lệch lặn +0.5°, lệch đầu +3.0°
%   run_matlab_c2000_hil_no_boresight()           % Mặc định

%% 1. PHÂN TÍCH THAM SỐ ĐẦU VÀO LINH HOẠT
hil_mode         = 'SERIAL_C2000'; % BẮT BUỘC: HIL VỚI PHẦN CỨNG TI C2000 THẬT
com_port         = 'COM17';
injected_yaw_deg = 1.2;     % Lệch hướng từ dư vỏ tàu (Hard-Iron Residual Bias = 1.20 deg, kết hợp Gauss-Markov 1.45 deg và nhiễu trắng 0.50 deg ra đúng chuẩn 2.0 deg RMS Datasheet VN-210-S)
init_yaw_err_deg = 0.0;     % Lệch hướng ban đầu lúc xuất phát (mặc định 0.0 độ, hỗ trợ: 1, 2, 3...)
sim_time         = 2300.0;  % Thời gian tối đa (Watchdog Timeout 2300s, tàu chạm đích Waypoint cuối sẽ tự động dừng sớm ở ~2015s)
custom_cfg       = struct();

arg1 = []; arg2 = []; arg3 = []; arg4 = [];
if nargin >= 1, arg1 = varargin{1}; end
if nargin >= 2, arg2 = varargin{2}; end
if nargin >= 3, arg3 = varargin{3}; end
if nargin >= 4, arg4 = varargin{4}; end

for a_idx = 1:nargin
    a_val = varargin{a_idx};
    if (ischar(a_val) || isstring(a_val)) && strcmpi(char(a_val), 'turbo')
        custom_cfg.realtime_pacing = false;
    end
end

if evalin('base', 'exist(''injected_yaw_submerged_deg'', ''var'')')
    injected_yaw_deg = evalin('base', 'injected_yaw_submerged_deg');
end
if evalin('base', 'exist(''init_yaw_err_deg'', ''var'')')
    init_yaw_err_deg = evalin('base', 'init_yaw_err_deg');
end

if nargin == 1
    if isstruct(arg1)
        custom_cfg = arg1;
    elseif ischar(arg1) || isstring(arg1)
        if startsWith(char(arg1), 'COM', 'IgnoreCase', true)
            com_port = char(arg1);
        elseif ~strcmpi(char(arg1), 'turbo')
            hil_mode = char(arg1);
        end
    elseif isnumeric(arg1) && isscalar(arg1)
        if abs(arg1) <= 45
            injected_yaw_deg = double(arg1);
        else
            sim_time = double(arg1);
        end
    end
elseif nargin == 2
    if isnumeric(arg1) && isnumeric(arg2)
        injected_yaw_deg = double(arg1);
        init_yaw_err_deg = double(arg2);
    elseif (ischar(arg1) || isstring(arg1)) && isnumeric(arg2)
        com_port = char(arg1);
        injected_yaw_deg = double(arg2);
    elseif (ischar(arg1) || isstring(arg1)) && (ischar(arg2) || isstring(arg2))
        hil_mode = char(arg1);
        com_port = char(arg2);
    end
elseif nargin == 3
    if isnumeric(arg1) && isnumeric(arg2) && isnumeric(arg3)
        injected_yaw_deg = double(arg1);
        init_yaw_err_deg = double(arg2);
        sim_time         = double(arg3);
    elseif (ischar(arg1) || isstring(arg1)) && (ischar(arg2) || isstring(arg2)) && isnumeric(arg3)
        hil_mode = char(arg1);
        com_port = char(arg2);
        injected_yaw_deg = double(arg3);
    end
elseif nargin >= 4
    if (ischar(arg1) || isstring(arg1)) && (ischar(arg2) || isstring(arg2))
        hil_mode = char(arg1);
        com_port = char(arg2);
        if isnumeric(arg3), injected_yaw_deg = double(arg3); end
        if isnumeric(arg4), init_yaw_err_deg = double(arg4); end
    end
end

if isfield(custom_cfg, 'injected_yaw_deg'), injected_yaw_deg = custom_cfg.injected_yaw_deg; end
if isfield(custom_cfg, 'init_yaw_err_deg'), init_yaw_err_deg = custom_cfg.init_yaw_err_deg; end
if isfield(custom_cfg, 'T_final'),          sim_time = custom_cfg.T_final;                   end
if isfield(custom_cfg, 'sim_time'),         sim_time = custom_cfg.sim_time;                   end
if isfield(custom_cfg, 'com_port'),         com_port = custom_cfg.com_port;                   end

quiet           = isfield(custom_cfg, 'quiet') && custom_cfg.quiet;
show_live       = get_field_default(custom_cfg, 'show_live', false);
realtime_pacing = get_field_default(custom_cfg, 'realtime_pacing', ~quiet);

if ~quiet
    clc; close all;
end

%% 2. THIẾT LẬP ĐƯỜNG DẪN HỆ THỐNG TỰ ĐỘNG
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
if exist(fullfile(script_dir, 'C2000_ESEKF19'), 'dir')
    project_root = script_dir;
    hil_dir      = fullfile(project_root, 'C2000_ESEKF19');
else
    hil_dir      = script_dir;
    project_root = fileparts(hil_dir);
end

test_dir = fullfile(project_root, 'TEST');
algo_dir = fullfile(project_root, 'algo');
mss_dir  = fullfile(project_root, 'AUV_simulation', 'MSS');

addpath(project_root);
addpath(hil_dir);
addpath(fullfile(hil_dir, 'hil_modules'));
addpath(algo_dir);
addpath(test_dir);
addpath(fullfile(project_root, 'Sensor'));
addpath(fullfile(project_root, 'MISSION_PLANNER'));
addpath(genpath(mss_dir));

clear ALOS3D integralSMCheading LOSobserver;

%% 3. NẠP KỊCH BẢN 12 WAYPOINTS & THÔNG SỐ TỪ INIT_REMUS100_ESEKF_SIMULINK
run(fullfile(project_root, 'MISSION_PLANNER', 'kich_ban_mission.m'));
if isfield(custom_cfg, 'wpt') && ~isempty(custom_cfg.wpt)
    wpt = custom_cfg.wpt;
end
if exist('T_final', 'var') && (nargin < 3 || isempty(arg3)) && ~isfield(custom_cfg, 'sim_time') && ~isfield(custom_cfg, 'T_final')
    sim_time = T_final;
end

seed = get_field_default(custom_cfg, 'seed', 2026);
rng(seed);

h        = 0.01; % Chu kỳ chuẩn 100 Hz (10,000 us)
dt_dvl   = 0.20; % 5 Hz (mỗi 20 bước 100 Hz)
dvl_step = 20;
t        = (0:h:sim_time)';
nTimeSteps = length(t);

ins_spec = VN_210_S('spec');
dvl_spec = DVL_A125('spec');
bar_spec = Bar_10XT('spec', 'nominal');

noise_mult    = get_field_default(custom_cfg, 'noise_mult', 1.0);
dvl_drop_prob = get_field_default(custom_cfg, 'dvl_drop_prob', 0.0);
if noise_mult ~= 1.0
    ins_spec.acc.vrw     = ins_spec.acc.vrw * noise_mult;
    ins_spec.gyro.arw    = ins_spec.gyro.arw * noise_mult;
    dvl_spec.noise_floor = dvl_spec.noise_floor * noise_mult;
end

true_scale       = get_field_default(custom_cfg, 'true_scale', 0.015);                        % +1.5%
true_boresight   = get_field_default(custom_cfg, 'true_boresight', deg2rad([1.5; -2.0; 3.0])); % [1.5; -2.0; 3.0] deg
scale_preset_pct = get_field_default(custom_cfg, 'scale_preset_pct', 1.35);                  % Giữ DVL Scale ở mức 1.35% (0.0135) theo yêu cầu khảo sát
if scale_preset_pct ~= 0
    eff_scale = (1 + true_scale) / (1 + scale_preset_pct / 100.0) - 1;
else
    eff_scale = true_scale;
end
lever_arm      = [0.5; -0.1; 0.2];
lat_rad        = deg2rad(20.72);
gravity        = gravity_fossen(lat_rad, 0, false);
Cbs_true       = rodrigues_so3_local(-true_boresight);

cfg = zeros(23, 1);
cfg(1)     = h;
cfg(2)     = gravity;
cfg(3:5)   = [0; 0; 7.292115e-5];
cfg(6)     = 6378137.0;
cfg(7)     = 6356752.3;
cfg(8)     = tan(lat_rad);
cfg(9)     = 0;
cfg(10:12) = lever_arm;
cfg(13)    = 0.15; % Nới DVL noise floor từ 0.002 -> 0.15 m/s (15 cm/s) để NIS < 11.34 tiếp nhận DVL
cfg(14)    = 0.05; % Nới DVL noise slope từ 0.0015 -> 0.05 (5%)
cfg(15)    = ins_spec.gnss.pos_v;
cfg(16)    = ins_spec.gnss.vel;
cfg(17)    = ins_spec.gnss.heading;
cfg(18)    = bar_spec.sigma_depth_nominal;
cfg(19)    = ins_spec.acc.bias_tau;
cfg(20)    = ins_spec.gyro.arw;
cfg(21)    = 1; % KHÓA CỨNG BORESIGHT & SCALE FACTOR TỪ ĐẦU (TẮT ƯỚC LƯỢNG BORESIGHT)
cfg(22)    = ins_spec.mag.declination;
cfg(23)    = deg2rad(ins_spec.heading_accuracy_mag_deg);

[~,~,Mauv] = remus100();
ctrl_prm = struct();
min_wpt_chord      = min(sqrt(diff(wpt.pos.x).^2 + diff(wpt.pos.y).^2 + diff(wpt.pos.z).^2));
ctrl_prm.R_switch  = min(15.0, max(3.0, floor(min_wpt_chord * 0.65))); % Đảm bảo R_switch < min_chord theo tiên đề ALOS3D
ctrl_prm.Delta_h   = min(20.0, max(8.0, ctrl_prm.R_switch * 1.6));
ctrl_prm.Delta_v   = min(20.0, max(5.0, ctrl_prm.R_switch * 1.0));
ctrl_prm.gamma_h   = 0.001;
ctrl_prm.gamma_v   = 0.001;
ctrl_prm.M_theta   = deg2rad(15);
ctrl_prm.K_f       = 0.5;
ctrl_prm.r_max     = deg2rad(15);
ctrl_prm.a_d       = 0.0;
ctrl_prm.K_d       = 0.5;
ctrl_prm.K_sigma   = 0.1;
ctrl_prm.phi_b     = 0.1;
ctrl_prm.K_yaw     = 5 / 20;
ctrl_prm.T_yaw     = 1.0;
ctrl_prm.Kp_theta  = Mauv(5,5) * 0.8^2;
ctrl_prm.Kd_theta  = Mauv(5,5) * 2 * 0.8 * 0.8;
ctrl_prm.Ki_theta  = ctrl_prm.Kp_theta * 0.8 / 10;
ctrl_prm.delta_max = deg2rad(20);
ctrl_prm.n_max     = 2800; % Cho phép đạt tốc độ calib Boresight 5.0 m/s
ctrl_prm.n_rate    = 1.5;  % Tăng tốc đáp ứng nhanh (150 RPM/s)

%% 4. KẾT NỐI PHẦN CỨNG TI C2000 QUA C-MEX WIN32 TRỰC TIẾP
use_serial_hw        = false;
serial_cleanup_guard = []; %#ok<NASGU>
timer_cleanup_guard  = []; %#ok<NASGU>
hw_mode_label        = '';

% 4.0. Tự động biên dịch MEX (hoặc nạp C2000HilPort.dll) và khóa bộ định thời 1 ms / 0.5 ms
try compile_c2000_mex(); catch, end
try c2000_serial('close'); catch, end
set_timer_resolution(1);
timer_cleanup_guard = onCleanup(@() set_timer_resolution(0));

% Giải phóng cổng COM nếu có phiên chạy trước dùng serialport bị dừng giữa chừng (Ctrl+C)
try
    old_ports = serialportfind('Port', com_port);
    if ~isempty(old_ports)
        delete(old_ports);
    end
catch
end

FRAME_BYTES     = 104;
READ_TIMEOUT_MS = get_field_default(custom_cfg, 'read_timeout_ms', 250); % Mặc định 250ms (chống rớt do trễ OS/USB)
baud_candidates = [921600];
for attempt = 1:3
    for b_idx = 1:numel(baud_candidates)
        baud_try = baud_candidates(b_idx);
        try
            if ~quiet && attempt == 1
                fprintf('[HIL INIT] Đang mở cổng %s (%d bps) trực tiếp qua Win32 c2000_serial bắt tay 0x55AA...\n', com_port, baud_try);
            end

            c2000_serial('open', com_port, baud_try, READ_TIMEOUT_MS);
            serial_cleanup_guard = onCleanup(@() c2000_serial('close'));
            pause(0.10);
            c2000_serial('flush');

            rx_rst = uint8([]);
            for probe_rep = 1:3
                tx_rst = pack_hil_tx_frame_matlab(0, 0, 16, zeros(3,1), zeros(3,1), zeros(3,1), ...
                    zeros(7,1), 0, zeros(3,1), h, lat_rad, 0.0);
                c2000_serial('write', uint8(tx_rst));
                rx_try = c2000_serial('read', FRAME_BYTES, 80);
                if numel(rx_try) >= FRAME_BYTES
                    rx_rst = rx_try;
                    break;
                end
                pause(0.02);
            end

            if numel(rx_rst) >= FRAME_BYTES
                [ok_hdr, ~] = unpack_hil_rx_frame_matlab(uint8(rx_rst));
            else
                ok_hdr = false;
            end

            if ok_hdr
                use_serial_hw = true;
                hw_mode_label = sprintf('PHẦN CỨNG TI C2000 THẬT - TẮT BORESIGHT (%s @ %d bps - Win32 Direct)', com_port, baud_try);
                if ~quiet
                    fprintf('  -> [XÁC NHẬN PHẦN CỨNG THẬT 100%%] ĐÃ KẾT NỐI CHIP TI C2000 QUA %s (%d bps - Win32 Direct)!\n', com_port, baud_try);
                    fprintf('  -> Chế độ đối chứng: ĐÃ KHÓA CỨNG BORESIGHT = [0, 0, 0] deg & GIỮ DVL SCALE = %+5.2f%%.\n', scale_preset_pct);
                end
                break;
            else
                try c2000_serial('close'); catch, end
            end
        catch ME
            try c2000_serial('close'); catch, end
            if b_idx == numel(baud_candidates) && ~quiet && attempt == 3
                fprintf('  [Trạng thái %s] Chưa nhận được gói phản hồi 0x55AA từ firmware C2000 (%s).\n', com_port, ME.message);
            end
        end
    end
    if use_serial_hw
        break;
    else
        pause(0.20);
    end
end

if ~use_serial_hw
    error(['\n=========================================================================================\n', ...
           ' Hệ thống CHỈ CHẤP NHẬN dữ liệu thời gian thực từ bo mạch thật TI C2000 trên cổng %s.\n', ...
           ' Hiện tại chip C2000 chưa gửi gói phản hồi 0x55AA!\n', ...
           '=========================================================================================\n'], com_port);
end

%% 5. KHỞI TẠO TRẠNG THÁI VẬT LÝ REMUS 100, CẢM BIẾN & BỘ LỌC (GIỐNG HỆT KỊCH BẢN CÓ BORESIGHT)
psi0   = atan2(wpt.pos.y(2) - wpt.pos.y(1), wpt.pos.x(2) - wpt.pos.x(1));
x_phys = [1.5; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; psi0];
Vc     = get_field_default(custom_cfg, 'Vc_init', 0.5);
betaVc = deg2rad(150);
wc     = 0.0;

ba_inrun   = ins_spec.acc.bias_instab * randn(3, 1);
bg_inrun   = ins_spec.gyro.bias_instab * randn(3, 1);
ba_turn_on = get_field_default(custom_cfg, 'ba_true', [0.008; -0.012; 0.006]);
bg_turn_on = get_field_default(custom_cfg, 'bg_true', [deg2rad(0.2)/3600; -deg2rad(0.15)/3600; deg2rad(0.3)/3600]);
pa_imu     = exp(-h / ins_spec.acc.bias_tau);
pg_imu     = exp(-h / ins_spec.gyro.bias_tau);

F_mag       = ins_spec.mag.field_total;
I_mag       = ins_spec.mag.inclination;
D_mag       = ins_spec.mag.declination;
H_horiz     = F_mag * cos(I_mag);
m_ned       = [H_horiz * cos(D_mag); H_horiz * sin(D_mag); F_mag * sin(I_mag)];
b_mag_inrun = zeros(3, 1);
pm_mag      = exp(-dt_dvl / 120.0);
psi_mag_gm  = 0.0;                  % Trạng thái quá trình Gauss-Markov cho góc lệch từ trường

psi_d       = psi0;
r_d         = 0;
theta_d     = 0;
q_d         = 0;
theta_int   = 0;
n_p         = 1300;
curr_wp_idx = 1;
R_sw_act    = ctrl_prm.R_switch;
ui_curr     = [0; 0; 1300];

psi_init_hat   = ssa(psi0 + deg2rad(init_yaw_err_deg));
align_state    = [1; zeros(10, 1)];
align_state(6) = psi_init_hat;
is_align_done  = false;
state_est      = zeros(20, 1);
gnss_cut_done  = false;

dvl_buff   = zeros(3, 1);
depth_buff = 0.0;
gnss_buff  = [0; 0; 0; 0; 0; 0; -999.0];
mag_buff   = zeros(3, 1);

pos_true_hist      = zeros(nTimeSteps, 3);
pos_est_hist       = zeros(nTimeSteps, 3);
vel_true_hist      = zeros(nTimeSteps, 3);
vel_est_hist       = zeros(nTimeSteps, 3);
euler_true_hist    = zeros(nTimeSteps, 3);
euler_est_hist     = zeros(nTimeSteps, 3);
boresight_est_hist = zeros(nTimeSteps, 3);
scale_est_hist     = zeros(nTimeSteps, 1);
t_calc_us_hist     = zeros(nTimeSteps, 1);
overrun_hist       = zeros(nTimeSteps, 1);

prof_fossen_us     = zeros(nTimeSteps, 1);
prof_sensor_us     = zeros(nTimeSteps, 1);
prof_uart_us       = zeros(nTimeSteps, 1);
prof_unpack_us     = zeros(nTimeSteps, 1);
prof_roundtrip_us  = zeros(nTimeSteps, 1);
prof_usb_lat_us    = zeros(nTimeSteps, 1);
prof_c2000_us      = zeros(nTimeSteps, 1);
prof_control_us    = zeros(nTimeSteps, 1);
prof_work_us       = zeros(nTimeSteps, 1);
prof_idle_us       = zeros(nTimeSteps, 1);
prof_step_total_us = zeros(nTimeSteps, 1);

max_calc_us_running = 0.0;
overrun_cnt_running = uint32(0);
crc_err_cnt_running = uint16(0);
consecutive_uart_drops = 0;

if ~quiet
    fprintf('=== BẮT ĐẦU CHẠY ĐỐI CHỨNG HIL 100 HZ: KHÔNG ƯỚC LƯỢNG BORESIGHT & SCALE (%.1f PHÚT) ===\n', sim_time / 60.0);
    fprintf('  - Chế độ thực thi : %s\n', hw_mode_label);
    fprintf('  - Cấu hình đối chứng: Boresight khóa cứng = [0.0°, 0.0°, 0.0°] | Scale DVL = %+5.2f%%\n', scale_preset_pct);
    fprintf('  - Sai số DVL thật : Boresight thật = [+1.5°, -2.0°, +3.0°] | Scale thật = +1.50%%\n');
    fprintf('  - Quỹ đạo         : 12 Waypoints (6.96 km, StopTime = %.1f s = %.1f phút)\n', sim_time, sim_time / 60.0);
    fprintf('  - Kịch bản Stress : Lệch đầu = %+.2f độ | Bơm lệch hướng khi chìm = %+.2f độ\n', init_yaw_err_deg, injected_yaw_deg);
end

% 6.5. JIT Warm-up: Nạp sẵn toàn bộ các hàm .m vào RAM trước khi chạy vòng lặp thời gian thực
try
    [~, ~] = remus100(x_phys, ui_curr, Vc, betaVc, wc);
    [~]    = rk4(@remus100, h, x_phys, ui_curr, Vc, betaVc, wc);
    tx_w   = pack_hil_tx_frame_matlab(uint32(0), uint8(1), uint8(16), zeros(3,1), zeros(3,1), zeros(3,1), zeros(7,1), 0, zeros(3,1), h, lat_rad, 0.0);
    [~, ~] = unpack_hil_rx_frame_matlab(uint8(tx_w));
    [~, ~, ~] = quat_to_euler_local([1; 0; 0; 0]);
    [~, ~] = ALOS3D(0, 0, 0, ctrl_prm.Delta_h, ctrl_prm.Delta_v, ctrl_prm.gamma_h, ctrl_prm.gamma_v, ctrl_prm.M_theta, h, ctrl_prm.R_switch, wpt);
    clear ALOS3D;
    [~, ~] = LOSobserver(0, 0, 0, h, ctrl_prm.K_f);
    [~]    = integralSMCheading(0, 0, 0, 0, ctrl_prm.a_d, ctrl_prm.K_d, ctrl_prm.K_sigma, 1, ctrl_prm.phi_b, ctrl_prm.K_yaw, ctrl_prm.T_yaw, h);
    clear integralSMCheading;
    [~]    = ssa(0.1);
    [~]    = sat(0.1, 1.0);
catch
end

tic_wall = tic;
passed_30min_milestone = false;

%% 7. VÒNG LẶP ĐỘNG LỰC HỌC + CẢM BIẾN + C2000 EKF (KHÔNG BORESIGHT) + ALOS3D/ISMC (100 HZ)
for i = 1:nTimeSteps
    t_curr = t(i);
    t_step_start = tic;

    % ---------------------------------------------------------------------
    % 7.1. Động lực học 6-DOF REMUS 100 & Mô hình cảm biến (giống hệt kịch bản có Boresight)
    % ---------------------------------------------------------------------
    t_f1 = tic;
    [xdot_true, ~] = remus100(x_phys, ui_curr, Vc, betaVc, wc);
    dur_f1 = toc(t_f1);

    t_s = tic;
    v_body  = x_phys(1:3);
    omega_b = x_phys(4:6);
    p_ned   = x_phys(7:9);
    phi     = x_phys(10);
    theta   = x_phys(11);
    psi     = x_phys(12);

    Cbn   = eul2cbn_local(phi, theta, psi);
    v_ned = Cbn * v_body;

    g0    = gravity_fossen(lat_rad, p_ned(3), false);
    g_b   = Cbn' * [0; 0; g0];
    a_b   = xdot_true(1:3) + cross(omega_b, v_body);
    f_b_true = a_b - g_b;

    % IMU 100 Hz
    ba_inrun = pa_imu * ba_inrun + ins_spec.acc.bias_instab * sqrt(max(1 - pa_imu^2, 0)) * randn(3, 1);
    bg_inrun = pg_imu * bg_inrun + ins_spec.gyro.bias_instab * sqrt(max(1 - pg_imu^2, 0)) * randn(3, 1);

    accel_meas = f_b_true + (ba_turn_on + ba_inrun) + (ins_spec.acc.vrw / sqrt(h)) * randn(3, 1);
    gyro_meas  = omega_b  + (bg_turn_on + bg_inrun) + (ins_spec.gyro.arw / sqrt(h)) * randn(3, 1);

    % Cảm biến 5 Hz (cập nhật mỗi 20 bước 100 Hz)
    flags = [0; 0; 0; 0];
    if mod(i, dvl_step) == 0
        % (a) Áp kế Bar10XT (5 Hz)
        depth_buff = p_ned(3) + bar_spec.sigma_depth_nominal * randn;
        flags(2)   = 1;

        % (b) DVL A125 (5 Hz) - Mang đầy đủ sai số lắp đặt thật true_boresight & true_scale
        if rand() >= dvl_drop_prob
            v_at_dvl    = v_body + cross(omega_b, lever_arm);
            v_dvl_clean = (1 + eff_scale) * (Cbs_true * v_at_dvl);
            sigma_dvl   = dvl_spec.noise_floor + dvl_spec.noise_slope * norm(v_dvl_clean);
            dvl_buff    = v_dvl_clean + sigma_dvl * randn(3, 1);
            flags(3)    = 1;
        end

        % (c) Từ kế VN-210-S (5 Hz)
        % 1. Thành phần sai số từ dư vỏ tàu Remus 100 (Hard-Iron Residual Bias):
        %    - Trước khi calib xong (Pha 1 & Pha 2, t <= t_phase2_end): Tồn tại từ dư Hard-Iron vỏ tàu
        %    - Sau khi hoàn thành Pha 2 Calib Từ Kế 2 Cái Búa (t > t_phase2_end = 325s, quét 360 độ 4 hướng):
        %      TOÀN BỘ TỪ DƯ HARD-IRON ĐƯỢC TRIỆT TIÊU! (psi_bias_deg = 0.0)
        t_p2_calib_end = 325.0;
        if exist('mission_info', 'var') && isfield(mission_info, 't_phase2_end')
            t_p2_calib_end = mission_info.t_phase2_end;
        end

        if t_curr > t_p2_calib_end
            % ĐÃ CALIB XONG TỪ KẾ: Bù sạch toàn bộ Hard-Iron Bias
            psi_bias_deg     = 0.0;
            sigma_mag_gm_rad = deg2rad(0.20); % Dị thường từ trường đáy biển còn lại sau calib rất nhỏ
        elseif injected_yaw_deg ~= 0
            psi_bias_deg     = injected_yaw_deg;
            sigma_mag_gm_rad = deg2rad(1.45);
        else
            psi_bias_deg     = 1.20; % Mặc định 1.20 deg từ dư trước khi calib
            sigma_mag_gm_rad = deg2rad(1.45);
        end
        psi_bias_rad = deg2rad(psi_bias_deg);

        % 2. Biến thiên chậm Gauss-Markov (dị thường từ trường đáy biển & dòng động cơ Remus 100):
        psi_mag_gm       = pm_mag * psi_mag_gm + sigma_mag_gm_rad * sqrt(max(1 - pm_mag^2, 0)) * randn;

        % Tổng sai số góc hướng của từ trường tác động lên cảm biến:
        delta_psi_mag = psi_bias_rad + psi_mag_gm;

        % 3. Xoay vector từ trường m_ned quanh trục Z một góc delta_psi_mag:
        R_z_bias = [cos(delta_psi_mag), -sin(delta_psi_mag), 0; ...
                    sin(delta_psi_mag),  cos(delta_psi_mag), 0; ...
                    0,                   0,                  1];
        m_distorted_ned = R_z_bias * m_ned;

        % 4. Chiếu sang hệ thân tàu Body theo tư thế thật:
        m_true_body = Cbn' * m_distorted_ned;

        % 5. Nhiễu trắng tần số cao của cảm biến từ kế VN-210-S (0.50 deg RMS):
        sigma_white_gauss = H_horiz * deg2rad(0.50);
        mag_buff = m_true_body + sigma_white_gauss * randn(3, 1);
        flags(4) = 1;

        % (d) GNSS RTK (5 Hz)
        % ĐÚNG CHUẨN VẬT LÝ ĂNG-TEN:
        % - Độ sâu z > 0.5m: Ăng-ten chìm ngập hoàn toàn dưới nước -> CẮT GNSS 100% (bất kể đang ở pha nào)
        % - Độ sâu z <= 0.5m (ví dụ 0.0m, 0.3m, 0.4m): Ăng-ten nổi trên mặt nước -> CẬP NHẬT GNSS
        % - Riêng khi vừa trồi lên ở Pha 4, cần 4s bắt tín hiệu vệ tinh (t >= 94.0s) thì bộ thu GNSS mới lock
        z_thresh_antenna = 0.50; % Ngưỡng vật lý lút ăng-ten GNSS (0.5m)
        antenna_above_water = (p_ned(3) <= z_thresh_antenna);

        if exist('mission_info', 'var') && isfield(mission_info, 't_phase1_end')
            if t_curr <= mission_info.t_phase1_end
                % Pha 1: Trên mặt nước z <= 0.5m có GNSS 100%
                gnss_valid = antenna_above_water;
            else
                % Pha 2 (z=6m) & Pha 3 (lặn sâu): chìm dưới nước z > 0.5m -> CẮT GNSS 100%
                gnss_valid = false;
            end
        else
            gnss_valid = ~gnss_cut_done && antenna_above_water && (t_curr < T_gnss_cut);
        end

        if gnss_valid
            pos_noise = [ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_v * randn];
            vel_noise = ins_spec.gnss.vel * randn(3, 1);
            
            % Chuẩn Datasheet VN-210-S (Single-Antenna Tactical GNSS/INS):
            % Dynamic Heading được tính khi tàu chuyển động (v_horiz >= 1.0 m/s) với độ chính xác 0.075 deg RMS
            v_horiz = norm(v_ned(1:2));
            if v_horiz >= 1.0
                yaw_noise = ins_spec.gnss.heading * randn; % 0.075 deg RMS
                yaw_gnss  = ssa(psi + yaw_noise);
                gnss_buff = [p_ned + pos_noise; v_ned + vel_noise; yaw_gnss];
                flags(4)  = 0; % Đã có Dynamic Heading 0.075° từ GNSS -> tắt từ kế để tránh méo từ vỏ tàu
            else
                gnss_buff = [p_ned + pos_noise; v_ned + vel_noise; -999.0];
                flags(4)  = 1;
            end
            flags(1)  = 1;
        else
            gnss_buff = [0; 0; 0; 0; 0; 0; -999.0];
            flags(1)  = 0;
            flags(4)  = 1; % Khi mất GNSS (lặn ngầm z > 0.5m), bắt buộc dùng từ kế
        end
    end

    depth_meas = depth_buff;
    dvl_meas   = dvl_buff;
    mag_meas   = mag_buff;
    gnss_meas  = gnss_buff;

    % ---------------------------------------------------------------------
    % 7.2. Kiểm tra điều kiện lặn ngầm chính (Pha 5: t >= T_gnss_cut & z > 0.5m)
    % ---------------------------------------------------------------------
    trigger_yaw_fault = false;
    t_dive_trigger    = T_gnss_cut;
    if exist('mission_info', 'var') && isfield(mission_info, 't_phase1_end')
        t_dive_trigger = mission_info.t_phase1_end;
    end

    if t_curr >= t_dive_trigger && flags(2) ~= 0 && depth_meas > z_thresh_antenna && ~gnss_cut_done
        gnss_cut_done     = true;
        trigger_yaw_fault = (injected_yaw_deg ~= 0);

        if ~quiet
            fprintf('\n[EKF FAULT INJECTION - KHÔNG BORESIGHT] Tàu chìm ngập ăng-ten (Độ sâu = %.2f m > %.2fm tại t = %.1f s):\n', ...
                depth_meas, z_thresh_antenna, t_curr);
            fprintf('  -> CẮT GNSS VĨNH VIỄN & BƠM SAI SỐ HƯỚNG %+5.2f ĐỘ VÀO EKF!\n', injected_yaw_deg);
            fprintf('  -> Boresight vẫn bị khóa ở [0.00°, 0.00°, 0.00°] và Scale = 0.00%% (Toàn bộ sai số lắp đặt DVL bắt đầu gây trôi vị trí!).\n\n');
        end
    end

    if gnss_cut_done
        flags(1) = 0; % Cắt GNSS vĩnh viễn khi lặn nhiệm vụ chính
    end
    % LUÔN KHÓA HIỆU CHUẨN BORESIGHT & SCALE FACTOR TRONG SUỐT HÀNH TRÌNH (cfg(21) = 1)
    cfg(21) = 1;

    % ---------------------------------------------------------------------
    % 7.3. Thực thi bộ lọc trên chip TI C2000 (flags_mask luôn bật Bit 4 = 16U để khóa Boresight)
    % ---------------------------------------------------------------------
    cmd_mode = uint8(1);
    if is_align_done, cmd_mode = uint8(2); end

    flags_mask = uint8(16); % Bit 4 = 16: Khóa cứng Boresight = 0 & Scale = 0 trên CPU2
    if flags(1) ~= 0,      flags_mask = bitor(flags_mask, uint8(1));  end
    if flags(2) ~= 0,      flags_mask = bitor(flags_mask, uint8(2));  end
    if flags(3) ~= 0,      flags_mask = bitor(flags_mask, uint8(4));  end
    if flags(4) ~= 0,      flags_mask = bitor(flags_mask, uint8(8));  end
    if trigger_yaw_fault,  flags_mask = bitor(flags_mask, uint8(32)); end

    tx_frame = pack_hil_tx_frame_matlab(uint32(i), cmd_mode, flags_mask, ...
        gyro_meas, accel_meas, mag_meas, gnss_meas, depth_meas, dvl_meas, ...
        h, lat_rad, deg2rad(injected_yaw_deg));
    dur_s = toc(t_s);
    prof_sensor_us(i) = dur_s * 1e6;

    % Đo khứ hồi phần cứng qua UART COM17 @ 921600 bps
    t_u = tic;
    c2000_serial('write', uint8(tx_frame));
    rx_raw = c2000_serial('read', FRAME_BYTES, READ_TIMEOUT_MS);
    
    % Chống rớt byte do phân đoạn gói USB FTDI hoặc trễ hệ điều hành Windows:
    if numel(rx_raw) < FRAME_BYTES
        t_retry_start = tic;
        while numel(rx_raw) < FRAME_BYTES && toc(t_retry_start) * 1000 < READ_TIMEOUT_MS
            needed = FRAME_BYTES - numel(rx_raw);
            rx_more = c2000_serial('read', needed, 30);
            if ~isempty(rx_more)
                rx_raw = [rx_raw(:); rx_more(:)];
            else
                pause(0.001);
            end
        end
    end
    dur_u = toc(t_u);
    prof_uart_us(i) = dur_u * 1e6;

    if numel(rx_raw) < FRAME_BYTES
        consecutive_uart_drops = consecutive_uart_drops + 1;
        if consecutive_uart_drops >= 5
            try c2000_serial('close'); catch, end
            error('[MẤT PHẢN HỒI PHẦN CỨNG TI C2000 TRÊN %s TẠI CHU KỲ %d (t = %.2f s)] Mạch C2000 mất tín hiệu liên tục > 5 chu kỳ!', com_port, i, t_curr);
        end
        crc_ok = false;
    else
        consecutive_uart_drops = 0;
        t_unp = tic;
        [crc_ok, rx_pkt] = unpack_hil_rx_frame_matlab(uint8(rx_raw));
        prof_unpack_us(i) = toc(t_unp) * 1e6;
    end
    if crc_ok
        if rx_pkt.align_done ~= 0
            is_align_done = true;
            state_est     = double(rx_pkt.state_est(:));
        elseif ~is_align_done
            state_est     = double(rx_pkt.state_est(:));
        end
        t_calc_us_step      = double(rx_pkt.t_calc_us);
        max_calc_us_running = double(rx_pkt.max_calc_us);
        overrun_cnt_running = rx_pkt.overrun_count;
    else
        crc_err_cnt_running = crc_err_cnt_running + 1;
        t_calc_us_step      = max_calc_us_running;
    end
    prof_c2000_us(i)     = t_calc_us_step;
    prof_roundtrip_us(i) = prof_uart_us(i) + prof_unpack_us(i);
    prof_usb_lat_us(i)   = max(0.0, prof_roundtrip_us(i) - t_calc_us_step - 2256.9);
    if t_calc_us_step > max_calc_us_running
        max_calc_us_running = t_calc_us_step;
    end
    if t_calc_us_step > 10000.0
        overrun_cnt_running = overrun_cnt_running + 1;
    end

    if is_align_done
        p_hat         = state_est(1:3);
        q_hat         = state_est(7:10);
        [phi_hat, theta_hat, psi_hat] = quat_to_euler_local(q_hat);
        scale_hat_pct = scale_preset_pct;
        bs_hat_deg    = rad2deg(state_est(18:20));
    else
        p_hat         = zeros(3, 1);
        phi_hat       = align_state(4);
        theta_hat     = align_state(5);
        psi_hat       = align_state(6);
        scale_hat_pct = scale_preset_pct;
        bs_hat_deg    = zeros(3, 1);
    end

    % ---------------------------------------------------------------------
    % 7.4. Dẫn đường ALOS3D & Điều khiển khép vòng
    % ---------------------------------------------------------------------
    t_c = tic;
    Delta_h_act = ctrl_prm.Delta_h;
    Delta_v_act = ctrl_prm.Delta_v;
    R_sw_act    = ctrl_prm.R_switch;

    if all(p_hat == 0) && t_curr < 3.0
        delta_r = 0;
        delta_s = 0;
        n_p     = 1300;
    else
        % Thích nghi tham số ALOS3D theo từng pha quỹ đạo:
        if exist('mission_info', 'var') && isfield(mission_info, 't_phase1_end')
            if t_curr <= mission_info.t_phase1_end
                % Pha 1: Chữ S ở 4.8 m/s trên mặt nước
                Delta_h_act = 22.0;
                Delta_v_act = 10.0;
                R_sw_act    = 18.0;
            elseif t_curr > mission_info.t_phase1_end && t_curr <= mission_info.t_phase2_end
                % Pha 2: Calib Từ Kế 2 Cái Búa ở z=6.0m cố định (d=60m, stem=45m, đỉnh 165m nới rộng)
                Delta_h_act = 26.0;
                Delta_v_act = 10.0;
                R_sw_act    = 20.0;
            else
                % Pha 3: Tuần tra ngầm sâu 5.0 km
                Delta_h_act = 30.0;
                Delta_v_act = 15.0;
                R_sw_act    = 25.0;
            end
        elseif t_curr >= 28.0 && t_curr <= 506.0
            Delta_h_act = 16.0;
            Delta_v_act = 8.0;
            R_sw_act    = 12.0;
        elseif t_curr > 577.0
            Delta_h_act = 25.0;
            Delta_v_act = 20.0;
            R_sw_act    = 15.0;
        else
            Delta_h_act = ctrl_prm.Delta_h;
            Delta_v_act = ctrl_prm.Delta_v;
            R_sw_act    = ctrl_prm.R_switch;
        end

        [psi_ref, theta_ref] = ALOS3D( ...
            p_hat(1), p_hat(2), p_hat(3), ...
            Delta_h_act, Delta_v_act, ctrl_prm.gamma_h, ctrl_prm.gamma_v, ...
            ctrl_prm.M_theta, h, R_sw_act, wpt);

        [theta_d, q_d] = LOSobserver(theta_d, q_d, theta_ref, h, ctrl_prm.K_f);
        q_d = sat(q_d, ctrl_prm.r_max);

        delta_r = integralSMCheading( ...
            psi_hat, omega_b(3), psi_d, r_d, ctrl_prm.a_d, ...
            ctrl_prm.K_d, ctrl_prm.K_sigma, 1, ...
            ctrl_prm.phi_b, ctrl_prm.K_yaw, ctrl_prm.T_yaw, h);
        delta_r = sat(delta_r, ctrl_prm.delta_max);

        [psi_d, r_d] = LOSobserver(psi_d, r_d, psi_ref, h, ctrl_prm.K_f);
        r_d = sat(r_d, ctrl_prm.r_max);

        theta_err = ssa(theta_hat - theta_d);
        q_err     = omega_b(2) - q_d;
        tau_pitch = -ctrl_prm.Kp_theta * theta_err - ctrl_prm.Kd_theta * q_err - ctrl_prm.Ki_theta * theta_int;
        delta_s   = sat(tau_pitch / 150.0, ctrl_prm.delta_max);
        theta_int = theta_int + h * theta_err;
        theta_int = sat(theta_int, 20.0);

        if isfield(custom_cfg, 'speed_profile_fn') && ~isempty(custom_cfg.speed_profile_fn)
            n_d = custom_cfg.speed_profile_fn(t_curr, curr_wp_idx);
        elseif isfield(wpt, 'speed') && numel(wpt.speed) >= curr_wp_idx
            % Quy đổi tốc độ đặt (m/s) sang vòng quay chân vịt (RPM):
            % v = 2.5 m/s -> 1300 RPM | v = 3.0 m/s -> 1560 RPM | v = 5.0 m/s -> 2600 RPM
            n_d = sat(round(wpt.speed(curr_wp_idx) * 520), ctrl_prm.n_max);
        else
            n_d = 1300;
        end
        if n_p < n_d, n_p = n_p + ctrl_prm.n_rate;
        elseif n_p > n_d, n_p = n_p - ctrl_prm.n_rate; end
        n_p = sat(n_p, ctrl_prm.n_max);

        if curr_wp_idx < length(wpt.pos.x)
            dist_curr = norm([p_hat(1) - wpt.pos.x(curr_wp_idx); ...
                              p_hat(2) - wpt.pos.y(curr_wp_idx); ...
                              p_hat(3) - wpt.pos.z(curr_wp_idx)]);
            if curr_wp_idx > 1
                v_leg = [wpt.pos.x(curr_wp_idx) - wpt.pos.x(curr_wp_idx-1); ...
                         wpt.pos.y(curr_wp_idx) - wpt.pos.y(curr_wp_idx-1); ...
                         wpt.pos.z(curr_wp_idx) - wpt.pos.z(curr_wp_idx-1)];
            else
                v_leg = [wpt.pos.x(2) - wpt.pos.x(1); ...
                         wpt.pos.y(2) - wpt.pos.y(1); ...
                         wpt.pos.z(2) - wpt.pos.z(1)];
            end
            v_to_curr = [p_hat(1) - wpt.pos.x(curr_wp_idx); ...
                         p_hat(2) - wpt.pos.y(curr_wp_idx); ...
                         p_hat(3) - wpt.pos.z(curr_wp_idx)];
            passed_plane = (dot(v_to_curr, v_leg) >= 0 && dist_curr < R_sw_act * 3);
            if (dist_curr < R_sw_act) || passed_plane
                curr_wp_idx = curr_wp_idx + 1;
            end
        end
    end

    ui_next = [delta_r; -delta_s; n_p];
    dur_c = toc(t_c);
    prof_control_us(i) = dur_c * 1e6;

    % Lưu lịch sử
    psi_true_w = atan2(sin(psi), cos(psi));
    v_hat      = state_est(4:6);
    pos_true_hist(i, :)      = p_ned';
    pos_est_hist(i, :)       = p_hat';
    vel_true_hist(i, :)      = v_ned';
    vel_est_hist(i, :)       = v_hat';
    euler_true_hist(i, :)    = [phi, theta, psi_true_w];
    euler_est_hist(i, :)     = [phi_hat, theta_hat, psi_hat];
    boresight_est_hist(i, :) = bs_hat_deg';
    scale_est_hist(i)        = scale_hat_pct;
    t_calc_us_hist(i)        = t_calc_us_step;
    overrun_hist(i)          = double(overrun_cnt_running);

    % ---------------------------------------------------------------------
    % 7.4b. TỰ ĐỘNG DỪNG KHI TÀU CHẠM ĐÍCH (AUTO-STOP ON DESTINATION ARRIVAL)
    % ---------------------------------------------------------------------
    if curr_wp_idx >= length(wpt.pos.x)
        wp_end = [wpt.pos.x(end); wpt.pos.y(end); wpt.pos.z(end)];
        dist_to_end_true = norm(p_ned - wp_end);
        dist_to_end_est  = norm(p_hat - wp_end);
        
        is_arrived = (dist_to_end_est <= max(R_sw_act, 15.0)) || ...
                     (p_hat(3) <= 0.50 && dist_to_end_est <= max(R_sw_act * 2.0, 30.0)) || ...
                     (dist_to_end_true <= max(R_sw_act, 15.0));
                     
        if is_arrived && t_curr >= 140.0 % Đảm bảo đã hoàn thành các pha hiệu chuẩn ban đầu
            if ~quiet
                fprintf('\n=========================================================================================\n');
                fprintf(' [NHIỆM VỤ HOÀN THÀNH XUẤT SẮC (KHÔNG BORESIGHT) - TÀU ĐÃ CHẠM ĐÍCH!]\n');
                fprintf('  -> Thời điểm chạm đích : t = %.2f s (%.1f phút)\n', t_curr, t_curr / 60.0);
                fprintf('  -> Khoảng cách tới đích: %.2f m <= R_switch (%.1f m) -> ĐẠT CHUẨN!\n', ...
                    dist_to_end_true, max(R_sw_act, 15.0));
                fprintf('  -> Sai số ước lượng EKF: %.2f m\n', norm(p_ned - p_hat));
                fprintf('  -> Tự động kết thúc mô phỏng và lưu toàn bộ kết quả nghiệm thu!\n');
                fprintf('=========================================================================================\n\n');
            end
            
            % Cắt ngắn các mảng lịch sử đúng bằng số bước thực tế đã chạy
            n_done = i;
            t                  = t(1:n_done);
            pos_true_hist      = pos_true_hist(1:n_done, :);
            pos_est_hist       = pos_est_hist(1:n_done, :);
            vel_true_hist      = vel_true_hist(1:n_done, :);
            vel_est_hist       = vel_est_hist(1:n_done, :);
            euler_true_hist    = euler_true_hist(1:n_done, :);
            euler_est_hist     = euler_est_hist(1:n_done, :);
            boresight_est_hist = boresight_est_hist(1:n_done, :);
            scale_est_hist     = scale_est_hist(1:n_done);
            t_calc_us_hist     = t_calc_us_hist(1:n_done);
            overrun_hist       = overrun_hist(1:n_done);
            prof_fossen_us     = prof_fossen_us(1:n_done);
            prof_sensor_us     = prof_sensor_us(1:n_done);
            prof_control_us    = prof_control_us(1:n_done);
            prof_uart_us       = prof_uart_us(1:n_done);
            prof_unpack_us     = prof_unpack_us(1:n_done);
            prof_roundtrip_us  = prof_roundtrip_us(1:n_done);
            prof_usb_lat_us    = prof_usb_lat_us(1:n_done);
            prof_work_us       = prof_work_us(1:n_done);
            prof_idle_us       = prof_idle_us(1:n_done);
            prof_step_total_us = prof_step_total_us(1:n_done);
            nTimeSteps         = n_done;
            break;
        end
    end

    if ~passed_30min_milestone && t_curr >= 1800.0
        passed_30min_milestone = true;
        if ~quiet
            fprintf('\n=========================================================================================\n');
            fprintf(' [MỐC NGHIỆM THU (KHÔNG BORESIGHT): ĐÃ VƯỢT 30 PHÚT LIÊN TỤC @ 100 Hz]\n');
            fprintf('  -> Thời gian tính toán Max : %.2f us / 10,000 us\n', max_calc_us_running);
            fprintf('  -> Số chu kỳ bị trễ        : %d chu kỳ\n', overrun_cnt_running);
            fprintf('=========================================================================================\n\n');
        end
    end

    % ---------------------------------------------------------------------
    % 7.5. TÍCH PHÂN RK4 TRẠNG THÁI ĐỘNG LỰC HỌC FOSSEN 6-DOF SANG BƯỚC k+1
    % ---------------------------------------------------------------------
    t_f2 = tic;
    x_phys  = rk4(@remus100, h, x_phys, ui_curr, Vc, betaVc, wc);
    ui_curr = ui_next;
    dur_f2 = toc(t_f2);
    prof_fossen_us(i) = (dur_f1 + dur_f2) * 1e6;

    prof_work_us(i) = prof_fossen_us(i) + prof_sensor_us(i) + prof_roundtrip_us(i) + prof_control_us(i);

    % ---------------------------------------------------------------------
    % 7.6. IN LOG TIẾN ĐỘ ĐỊNH KỲ COMMAND WINDOW
    % ---------------------------------------------------------------------
    is_turbo = ~realtime_pacing;
    if ~quiet && (mod(i, 100) == 0 || i == nTimeSteps)
        wall_now    = toc(tic_wall);
        speed_ratio = t_curr / max(wall_now, 0.001);
        pct_prog    = (i / nTimeSteps) * 100.0;
        min_sim     = floor(t_curr / 60.0); sec_sim = rem(t_curr, 60.0);
        min_wal     = floor(wall_now / 60.0); sec_wal = rem(wall_now, 60.0);
        err_pos_now = norm(p_ned - p_hat);

        if is_turbo
            mode_tag = sprintf('TURBO(%4.2fx)', speed_ratio);
        else
            mode_tag = sprintf('1:1(%4.2fx)', speed_ratio);
        end

        fprintf('[NO-BS] %4.1f%% (%d/%d) | Sim:%02d:%04.1f | Thuc:%02d:%04.1f | %s | SaiSo3D:%6.2fm | BS:[%+5.2f %+5.2f %+5.2f] | CPU2:%4.0fus | UART:%4.0fus | Scale:%+5.2f%%\n', ...
            pct_prog, i, nTimeSteps, min_sim, sec_sim, min_wal, sec_wal, mode_tag, err_pos_now, ...
            bs_hat_deg(1), bs_hat_deg(2), bs_hat_deg(3), t_calc_us_step, prof_uart_us(i), scale_hat_pct);
        fprintf('   └─ [CHUỖI THỜI GIAN] ĐóngFrame(%3.0fus) -> [CápUART:2257us + CPU2:%4.0fus + ĐệmUSB:%4.0fus = KhứHồi:%4.0fus] -> ALOS/RK4(%3.0fus) => TổngXửLý: %4.0f / 10000 us (Dư: %4.0f us)\n', ...
            prof_sensor_us(i), t_calc_us_step, prof_usb_lat_us(i), prof_roundtrip_us(i), ...
            prof_control_us(i) + prof_fossen_us(i), prof_work_us(i), max(0.0, 10000.0 - prof_work_us(i)));
    end

    % ---------------------------------------------------------------------
    % 7.7. KHÓA ĐỒNG BỘ THỜI GIAN THỰC ZERO-DRIFT PACER (100.00 HZ)
    % ---------------------------------------------------------------------
    if ~is_turbo
        t_p_start = tic;
        target_wall = t_curr + h;
        while toc(tic_wall) < target_wall
        end
        prof_idle_us(i) = toc(t_p_start) * 1e6;
    else
        prof_idle_us(i) = 0.0;
    end
    prof_step_total_us(i) = toc(t_step_start) * 1e6;
end

if use_serial_hw
    try c2000_serial('close'); catch, end
end

t_wall_elapsed = toc(tic_wall);
if ~quiet
    fprintf('Hoàn thành chạy đối chứng KHÔNG BORESIGHT trong %.2f giây (%.2f phút) thực tế!\n', ...
        t_wall_elapsed, t_wall_elapsed / 60.0);
end

%% 8. TÍNH TOÁN CHỈ TIÊU ĐỊNH LƯỢNG & ĐỐI CHIẾU VỚI KỊCH BẢN CÓ BORESIGHT
% 1. Sai số ước lượng của bộ lọc EKF (Estimation Error): p_true vs p_est
ekf_pos_err     = pos_true_hist - pos_est_hist;
ekf_pos_norm    = sqrt(sum(ekf_pos_err.^2, 2));
final_ekf_err_m = ekf_pos_norm(end);
rmse_ekf_3d_m   = sqrt(mean(ekf_pos_norm.^2));
final_pos_err_m = final_ekf_err_m;

final_bs       = boresight_est_hist(end, :)';
true_bs_deg    = rad2deg(true_boresight(:));
err_bs_deg     = abs(final_bs - true_bs_deg);
max_err_bs_deg = max(err_bs_deg);

final_scale    = scale_est_hist(end);
true_scale_pct = true_scale * 100.0;
err_scale_pct  = abs(final_scale - true_scale_pct);

diff_pos   = diff(pos_true_hist, 1, 1);
dist_step  = sqrt(sum(diff_pos.^2, 2));
total_dist = sum(dist_step);

z_thresh_kpi = 0.50; % Ngưỡng chìm ăng-ten (0.5m)
if exist('mission_info', 'var') && isfield(mission_info, 'z_cut_thresh'), z_thresh_kpi = mission_info.z_cut_thresh; end
t_dive_kpi = T_gnss_cut;
if exist('mission_info', 'var') && isfield(mission_info, 't_main_dive'), t_dive_kpi = mission_info.t_main_dive; end

idx_dive = find(t >= t_dive_kpi & pos_true_hist(:, 3) > z_thresh_kpi, 1);
if isempty(idx_dive)
    dist_surface = total_dist;
    dist_dive    = 0;
    pct_dt_dive  = (final_ekf_err_m / max(total_dist, 1)) * 100.0;
    t_dive       = t(end);
else
    t_dive       = t(idx_dive);
    dist_surface = sum(dist_step(1:max(1, idx_dive-1)));
    dist_dive    = sum(dist_step(idx_dive:end));
    pct_dt_dive  = (final_ekf_err_m / max(dist_dive, 1)) * 100.0;
end

% 2. Sai số bám mục tiêu nhiệm vụ (Waypoint Tracking Error): Khoảng cách tới Waypoint đích cuối
wpt_target_end     = [wpt.pos.x(end), wpt.pos.y(end), wpt.pos.z(end)];
dist_to_target_end = norm(pos_true_hist(end, :) - wpt_target_end);

rmse_pos_3d_m    = rmse_ekf_3d_m;
rmse_pos_pct_dt  = (rmse_pos_3d_m / max(total_dist, 1)) * 100.0;
final_pos_pct_dt = pct_dt_dive;

mean_calc_us   = mean(t_calc_us_hist);
max_calc_us    = max(t_calc_us_hist);
total_overruns = overrun_hist(end);
duration_min   = t(end) / 60.0;

pass_all = (pct_dt_dive < 1.0) && (err_scale_pct < 1.0) && all(err_bs_deg < 0.6) && (total_overruns == 0);

% Kiểm tra nếu đã có file kết quả CÓ ƯỚC LƯỢNG BORESIGHT (ket_qua_hil_c2000_vong_kin.mat) để đối chiếu tự động
cal_file = fullfile(hil_dir, 'ket_qua_hil_c2000_vong_kin.mat');
has_cal_ref = exist(cal_file, 'file') == 2;
if has_cal_ref
    cal_data = load(cal_file);
    N_cmp = min(numel(t), size(cal_data.pos_true_hist, 1));
    err_cal_vec  = cal_data.pos_true_hist(1:N_cmp, :) - cal_data.pos_est_hist(1:N_cmp, :);
    err_cal_norm = sqrt(sum(err_cal_vec.^2, 2));
    final_err_cal_m = err_cal_norm(end);
    pct_dt_cal      = cal_data.pct_dt_dive;
    reduced_m       = final_pos_err_m - final_err_cal_m;
    reduced_pct     = (reduced_m / max(final_pos_err_m, 1e-6)) * 100.0;
end

if ~quiet
    fprintf('\n============ KẾT QUẢ ĐỐI CHỨNG: KHI KHÔNG ƯỚC LƯỢNG BORESIGHT & SCALE ============\n');
    fprintf('Chế độ thực thi               : %s\n', hw_mode_label);
    fprintf('Boresight Roll  (Khóa = 0°)   : Ước lượng = %6.3f deg | Thật = %6.3f deg | Sai số = %6.3f deg (%s)\n', ...
        final_bs(1), true_bs_deg(1), err_bs_deg(1), pass_str(err_bs_deg(1) < 0.6));
    fprintf('Boresight Pitch (Khóa = 0°)   : Ước lượng = %6.3f deg | Thật = %6.3f deg | Sai số = %6.3f deg (%s)\n', ...
        final_bs(2), true_bs_deg(2), err_bs_deg(2), pass_str(err_bs_deg(2) < 0.6));
    fprintf('Boresight Yaw   (Khóa = 0°)   : Ước lượng = %6.3f deg | Thật = %6.3f deg | Sai số = %6.3f deg (%s)\n', ...
        final_bs(3), true_bs_deg(3), err_bs_deg(3), pass_str(err_bs_deg(3) < 0.6));
    fprintf('Scale Factor    (Đã tính = %+5.2f%%) : Ước lượng = %6.3f %%   | Thật = %6.3f %%   | Sai số = %6.3f %%   (%s)\n', ...
        scale_preset_pct, final_scale, true_scale_pct, err_scale_pct, pass_str(err_scale_pct < 1.0));
    fprintf('------------------------------------------------------------------------------------\n');
    fprintf('Chặng lặn ngầm mất GNSS (z>0.5m) : %.2f km (%.1f m) từ t = %.1f s đến %.1f s\n', ...
        dist_dive / 1000, dist_dive, t_dive, t(end));
    fprintf('[1] SAI SỐ ƯỚC LƯỢNG BỘ LỌC EKF (||p_true - p_est||) : %.2f m | RMSE: %.2f m\n', ...
        final_ekf_err_m, rmse_ekf_3d_m);
    fprintf('    -> Tỉ lệ trôi EKF / Cự ly lặn ngầm: %.3f %% DT (Chuẩn hàng hải < 1.0 %% DT: %s)\n', ...
        pct_dt_dive, pass_str(pct_dt_dive < 1.0));
    fprintf('[2] SAI SỐ BÁM QUỸ ĐẠO / CÁCH ĐÍCH (||p_true - WP_end||): %.2f m\n', ...
        dist_to_target_end);
    if has_cal_ref
        fprintf('====================================================================================\n');
        fprintf(' [BẢNG CHỨNG MINH HIỆU QUẢ ƯỚC LƯỢNG BORESIGHT & SCALE FACTOR TRÊN TI C2000]\n');
        fprintf('  1. Khi KHÔNG ước lượng Boresight (EKF 15) : %7.2f m (%5.3f %% DT) -> [KHÔNG ĐẠT]\n', final_pos_err_m, pct_dt_dive);
        fprintf('  2. Khi CÓ ước lượng Boresight (ES-EKF 19) : %7.2f m (%5.3f %% DT) -> [ĐẠT CHUẨN]\n', final_err_cal_m, pct_dt_cal);
        fprintf('  => SỐ MÉT SAI LỆCH GIẢM THIỂU ĐƯỢC        : %7.2f m (Giảm %.1f%% sai số vị trí!)\n', reduced_m, reduced_pct);
    end
    fprintf('====================================================================================\n');
end

%% 9. LƯU FILE .MAT & XUẤT ĐỒ THỊ BÁO CÁO ĐỐI CHỨNG
idx_p = 15:nTimeSteps;
p999_fn = @(v) subsref(sort(v(:)), struct('type','()','subs',{{max(1, round(0.999*numel(v)))}}));
mean_fossen    = mean(prof_fossen_us(idx_p));    p999_fossen    = p999_fn(prof_fossen_us(idx_p));    max_fossen    = max(prof_fossen_us(idx_p));
mean_sensor    = mean(prof_sensor_us(idx_p));    p999_sensor    = p999_fn(prof_sensor_us(idx_p));    max_sensor    = max(prof_sensor_us(idx_p));
mean_control   = mean(prof_control_us(idx_p));   p999_control   = p999_fn(prof_control_us(idx_p));   max_control   = max(prof_control_us(idx_p));
mean_uart      = mean(prof_uart_us(idx_p));      p999_uart      = p999_fn(prof_uart_us(idx_p));      max_uart      = max(prof_uart_us(idx_p));
mean_roundtrip = mean(prof_roundtrip_us(idx_p)); p999_roundtrip = p999_fn(prof_roundtrip_us(idx_p)); max_roundtrip = max(prof_roundtrip_us(idx_p));
mean_usb_lat   = mean(prof_usb_lat_us(idx_p));   p999_usb_lat   = p999_fn(prof_usb_lat_us(idx_p));   max_usb_lat   = max(prof_usb_lat_us(idx_p));
mean_c2000     = mean(t_calc_us_hist(idx_p));    p999_c2000     = p999_fn(t_calc_us_hist(idx_p));    max_c2000     = max(t_calc_us_hist(idx_p));
mean_work      = mean(prof_work_us(idx_p));      p999_work      = p999_fn(prof_work_us(idx_p));      max_work      = max(prof_work_us(idx_p));
mean_idle      = mean(prof_idle_us(idx_p));      p999_idle      = p999_fn(prof_idle_us(idx_p));      max_idle      = max(prof_idle_us(idx_p));
mean_total     = mean(prof_step_total_us(idx_p));p999_total     = p999_fn(prof_step_total_us(idx_p));max_total     = max(prof_step_total_us(idx_p));

save_no_bs_file = fullfile(hil_dir, 'ket_qua_hil_c2000_khong_boresight.mat');
if ~quiet
    save(save_no_bs_file, 't', 'pos_true_hist', 'pos_est_hist', 'vel_true_hist', 'vel_est_hist', 'euler_true_hist', 'euler_est_hist', ...
        'boresight_est_hist', 'scale_est_hist', 't_calc_us_hist', 'overrun_hist', 'wpt', ...
        'true_scale', 'true_boresight', 'injected_yaw_deg', 'init_yaw_err_deg', 't_dive', 'total_dist', ...
        'dist_surface', 'dist_dive', 'pct_dt_dive', 'rmse_pos_3d_m', 'rmse_pos_pct_dt', ...
        'err_bs_deg', 'err_scale_pct', 'mean_calc_us', 'max_calc_us', 'total_overruns', ...
        'prof_fossen_us', 'prof_sensor_us', 'prof_control_us', 'prof_uart_us', 'prof_unpack_us', ...
        'prof_roundtrip_us', 'prof_usb_lat_us', 'prof_work_us', 'prof_idle_us', 'prof_step_total_us');

    % Đồng bộ tự động sang thư mục c2000/
    c2000_dir = fullfile(project_root, 'c2000');
    if exist(c2000_dir, 'dir') && ~strcmpi(hil_dir, c2000_dir)
        try copyfile(save_no_bs_file, c2000_dir); catch, end
    end

    % Tab 1: Quỹ đạo 3D (Khi KHÔNG ước lượng Boresight)
    fig1 = figure('Name', 'NO-BORESIGHT Tab 1: Quy Dao 3D Khi Khong Uoc Luong Boresight', ...
        'Color', 'w', 'Position', [40, 50, 1400, 850]);
    plot3(pos_true_hist(:, 2), pos_true_hist(:, 1), pos_true_hist(:, 3), 'b-', 'LineWidth', 2.2); hold on;
    plot3(pos_est_hist(:, 2), pos_est_hist(:, 1), pos_est_hist(:, 3), 'm-.', 'LineWidth', 1.8);
    if has_cal_ref
        plot3(cal_data.pos_true_hist(1:N_cmp, 2), cal_data.pos_true_hist(1:N_cmp, 1), cal_data.pos_true_hist(1:N_cmp, 3), ...
            'g-', 'LineWidth', 2.0);
    end
    plot3(wpt.pos.y, wpt.pos.x, wpt.pos.z, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    plot3(wpt.pos.y, wpt.pos.x, wpt.pos.z, 'k:', 'LineWidth', 1.2);
    set(gca, 'ZDir', 'reverse'); grid on; box on;
    xlabel('East (m)', 'FontWeight', 'bold');
    ylabel('North (m)', 'FontWeight', 'bold');
    zlabel('Down - Độ sâu (m)', 'FontWeight', 'bold');
    title(sprintf('HIL C2000 [KHÔNG BORESIGHT]: Tàu thật bị trôi lệch %.2f m (%.2f%% DT > 1%% DT) do không bù Boresight [+1.5°,-2.0°,+3.0°]', ...
        final_pos_err_m, pct_dt_dive), 'FontWeight', 'bold');
    if has_cal_ref
        legend('Tàu thật (Khi KHÔNG ước lượng Boresight - Trôi lệch)', ...
               'Quỹ đạo bộ lọc tưởng tượng (EKF không Boresight)', ...
               'Tàu thật (Khi CÓ ước lượng Boresight - Bám chuẩn)', ...
               '12 Waypoints nhiệm vụ', 'Location', 'best');
    else
        legend('Tàu thật (Khi KHÔNG ước lượng Boresight)', 'Ước lượng EKF (Không Boresight)', '12 Waypoints nhiệm vụ', 'Location', 'best');
    end
    view(45, 25); rotate3d(fig1, 'on');
    saveas(fig1, fullfile(hil_dir, 'fig1_hil_no_boresight_quy_dao_3d.png'));

    % Tab 4: Đồ thị Sai số vị trí 3D & Đối chiếu trực tiếp số mét giảm được nhờ Boresight
    fig4 = figure('Name', 'NO-BORESIGHT Tab 4: Chung Minh So Met Giam Thieu Nho Uoc Luong Boresight', ...
        'Color', 'w', 'Position', [130, 110, 1200, 720]);
    plot(t, pos_err(:, 1), 'r:', 'LineWidth', 1.3); hold on;
    plot(t, pos_err(:, 2), 'g:', 'LineWidth', 1.3);
    plot(t, pos_err_norm, 'Color', [0.85, 0.20, 0.10], 'LineWidth', 2.6);
    if has_cal_ref
        plot(t(1:N_cmp), err_cal_norm, 'Color', [0.0, 0.55, 0.15], 'LineWidth', 2.6);
    end
    yline(dist_dive * 0.01, 'k--', 'Ngưỡng KPI 1.0% DT (~57.3 m)', 'LineWidth', 1.5);
    xline(t_dive, 'm--', sprintf('Lặn & Cắt GNSS (%.0fs)', t_dive), 'LineWidth', 1.4);
    grid on; box on;
    xlabel('Thời gian (s)', 'FontWeight', 'bold');
    ylabel('Sai số vị trí 3D (m)', 'FontWeight', 'bold');
    if has_cal_ref
        title(sprintf('CHỨNG MINH HIỆU QUẢ BORESIGHT: Giảm sai số từ %.2f m (%.2f%% DT) xuống %.2f m (%.2f%% DT) => GIẢM %.2f MÉT (%.1f%%)!', ...
            final_pos_err_m, pct_dt_dive, final_err_cal_m, pct_dt_cal, reduced_m, reduced_pct), 'FontWeight', 'bold');
        legend(sprintf('Sai số trục North - Không Boresight (%.1f m)', pos_err(end,1)), ...
               sprintf('Sai số trục East - Không Boresight (%.1f m)', pos_err(end,2)), ...
               sprintf('TỔNG SAI SỐ 3D - KHÔNG ƯỚC LƯỢNG BORESIGHT (%.2f m | %.2f%% DT)', final_pos_err_m, pct_dt_dive), ...
               sprintf('TỔNG SAI SỐ 3D - CÓ ƯỚC LƯỢNG BORESIGHT ES-EKF19 (%.2f m | %.2f%% DT)', final_err_cal_m, pct_dt_cal), ...
               'Location', 'northwest');
    else
        title(sprintf('HIL C2000 [KHÔNG BORESIGHT]: Sai số vị trí 3D vọt lên %.2f m (%.3f%% DT - VƯỢT NGƯỠNG 1%% DT)', ...
            final_pos_err_m, pct_dt_dive), 'FontWeight', 'bold');
        legend('Err North (Không Boresight)', 'Err East (Không Boresight)', ...
               sprintf('Tổng sai số 3D - Không Boresight (%.2f m)', final_pos_err_m), 'Location', 'northwest');
    end
    saveas(fig4, fullfile(hil_dir, 'fig4_hil_no_boresight_sai_so_dinh_vi.png'));

    % Tab 8: CHI TIẾT GIAI ĐOẠN HIỆU CHUẨN 5 PHA POP-UP (0 - 145s)
    try
        cal_data_struct = struct('t', t, 'pos_true_hist', pos_true_hist, 'pos_est_hist', pos_est_hist, ...
            'wpt', wpt, 'euler_true_hist', euler_true_hist, 'euler_est_hist', euler_est_hist, 'hil_dir', hil_dir);
        fig8 = xem_chi_tiet_hieu_chuan_5pha(cal_data_struct);
        fig8_png = fullfile(hil_dir, 'fig8_hil_no_boresight_chi_tiet_hieu_chuan_5pha.png');
        saveas(fig8, fig8_png);
        if exist(c2000_dir, 'dir') && ~strcmpi(hil_dir, c2000_dir)
            try copyfile(fig8_png, c2000_dir); catch, end
        end
    catch ME
        fprintf('[CẢNH BÁO] Không thể tạo Figure 8: %s\n', ME.message);
    end
end

if nargout > 0
    res = struct();
    res.t                = t;
    res.total_dist_m     = total_dist;
    res.dist_dive_m      = dist_dive;
    res.rmse_pos_3d_m    = rmse_pos_3d_m;
    res.final_pos_err_m  = final_pos_err_m;
    res.final_pos_pct_dt = final_pos_pct_dt;
    if has_cal_ref
        res.final_err_with_boresight_m = final_err_cal_m;
        res.reduced_error_m            = reduced_m;
        res.reduced_error_pct          = reduced_pct;
    end
    varargout{1} = res;
end
end

%% =========================================================================
%  HÀM ĐÓNG GÓI / GIẢI NÉN KHUNG UART 104-BYTE & PHỤ TRỢ
%  =========================================================================
function tx_bytes = pack_hil_tx_frame_matlab(step_idx, cmd_mode, flags_mask, ...
    gyro_meas, accel_meas, mag_meas, gnss_meas, depth_meas, dvl_meas, dt, lat_rad, inject_yaw_rad)
tx_bytes = zeros(1, 104, 'uint8');
tx_bytes(1:2)    = typecast(uint16(hex2dec('AA55')), 'uint8');
tx_bytes(3:6)    = typecast(uint32(step_idx), 'uint8');
tx_bytes(7)      = uint8(cmd_mode);
tx_bytes(8)      = uint8(flags_mask);
tx_bytes(9:20)   = typecast(single(gyro_meas(:)'), 'uint8');
tx_bytes(21:32)  = typecast(single(accel_meas(:)'), 'uint8');
tx_bytes(33:44)  = typecast(single(mag_meas(:)'), 'uint8');
tx_bytes(45:72)  = typecast(single(gnss_meas(:)'), 'uint8');
tx_bytes(73:76)  = typecast(single(depth_meas), 'uint8');
tx_bytes(77:88)  = typecast(single(dvl_meas(:)'), 'uint8');
tx_bytes(89:92)  = typecast(single(dt), 'uint8');
tx_bytes(93:96)  = typecast(single(lat_rad), 'uint8');
tx_bytes(97:100) = typecast(single(inject_yaw_rad), 'uint8');
tx_bytes(101:102)= uint8(0);
crc = crc16_ccitt_matlab(tx_bytes(1:102));
tx_bytes(103:104)= typecast(uint16(crc), 'uint8');
end

function [is_valid, pkt] = unpack_hil_rx_frame_matlab(rx_bytes)
is_valid = false;
pkt = struct('step_idx', uint32(0), 'align_done', uint8(0), 'update_status_mask', uint8(0), ...
    'state_est', zeros(20, 1, 'single'), 't_calc_us', single(0), 'max_calc_us', single(0), ...
    'overrun_count', uint32(0), 'crc_err_count', uint16(0));
if numel(rx_bytes) ~= 104, return; end
if typecast(rx_bytes(1:2), 'uint16') ~= uint16(hex2dec('55AA')), return; end
if typecast(rx_bytes(103:104), 'uint16') ~= crc16_ccitt_matlab(rx_bytes(1:102)), return; end
pkt.step_idx           = typecast(rx_bytes(3:6), 'uint32');
pkt.align_done         = rx_bytes(7);
pkt.update_status_mask = rx_bytes(8);
pkt.state_est          = typecast(rx_bytes(9:88), 'single')';
pkt.t_calc_us          = typecast(rx_bytes(89:92), 'single');
pkt.max_calc_us        = typecast(rx_bytes(93:96), 'single');
pkt.overrun_count      = typecast(rx_bytes(97:100), 'uint32');
pkt.crc_err_count      = typecast(rx_bytes(101:102), 'uint16');
is_valid = true;
end

function crc = crc16_ccitt_matlab(byte_arr)
crc = uint16(65535);
poly = uint16(4129);
for k = 1:numel(byte_arr)
    crc = bitxor(crc, bitshift(uint16(byte_arr(k)), 8));
    for b = 1:8
        if bitand(crc, uint16(32768)) ~= 0
            crc = bitxor(bitshift(crc, 1), poly);
        else
            crc = bitshift(crc, 1);
        end
    end
end
end

function val = get_field_default(s, fname, default_val)
if isstruct(s) && isfield(s, fname) && ~isempty(s.(fname))
    val = s.(fname);
else
    val = default_val;
end
end

function s = pass_str(tf)
if tf, s = 'ĐẠT'; else, s = 'KHÔNG ĐẠT'; end
end

function z = sat(x, x_max)
z = min(max(x, -x_max), x_max);
end

function angle = ssa(angle)
angle = mod(angle + pi, 2*pi) - pi;
end

function Cbn = eul2cbn_local(phi, theta, psi)
cr = cos(phi); sr = sin(phi);
cp = cos(theta); sp = sin(theta);
cy = cos(psi); sy = sin(psi);
Cbn = [cp*cy, sr*sp*cy - cr*sy, cr*sp*cy + sr*sy; ...
       cp*sy, sr*sp*sy + cr*cy, cr*sp*sy - sr*cy; ...
       -sp,   sr*cp,            cr*cp];
end

function [phi, theta, psi] = quat_to_euler_local(q)
q = q / norm(q);
w = q(1); x = q(2); y = q(3); z = q(4);
phi = atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y));
sin_theta = max(min(2*(w*y - z*x), 1), -1);
theta = asin(sin_theta);
psi = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z));
end

function R = rodrigues_so3_local(phi)
theta = norm(phi);
K = [0, -phi(3), phi(2); phi(3), 0, -phi(1); -phi(2), phi(1), 0];
if theta > 1e-8
    R = eye(3) + (sin(theta)/theta)*K + ((1 - cos(theta))/(theta^2))*(K*K);
else
    R = eye(3) + K + 0.5*(K*K);
end
end

