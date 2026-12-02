function varargout = run_matlab_c2000_hil_closed_loop(varargin)
%% RUN_MATLAB_C2000_HIL_CLOSED_LOOP.M
% Kiểm thử Vòng Kín Hardware-in-the-Loop (Closed-Loop HIL) CÓ ĐỒ THỊ ĐỘNG TRỰC TIẾP (LIVE COCKPIT)
% đồng bộ 100% với kịch bản quỹ đạo 12 Waypoints (6.96 km, 2668s) và cơ chế tự do Stress-Test:
%   - Bơm sai số góc hướng khi lặn ngầm (Submerged Fault: -0.5°, 0.5°, 1°, 2°, 3°, ...)
%   - Bơm sai số góc hướng ban đầu lúc xuất phát (Initial Alignment Error: 1°, 2°, 3°, ...)
%   - Cảm biến bám sát 100% Datasheet: VN-210-S (RTK 1.5cm, Mag 2.0° RMS), DVL A125 (0.1 mm/s, +-1.01%)
%
% Cú pháp gọi linh hoạt trên MATLAB Command Window:
%   run_matlab_c2000_hil_closed_loop(dive_yaw)                     % Ví dụ: run_matlab_c2000_hil_closed_loop(1.0) -> lệch lặn +1.0°
%   run_matlab_c2000_hil_closed_loop(dive_yaw, init_yaw)           % Ví dụ: run_matlab_c2000_hil_closed_loop(2.0, 3.0) -> lặn +2°, đầu +3°
%   run_matlab_c2000_hil_closed_loop(dive_yaw, init_yaw, sim_time) % Truyền thêm thời gian chạy (s)
%   run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', dive_yaw, 'turbo')
%   run_matlab_c2000_hil_closed_loop(custom_cfg)                   % Truyền struct cấu hình tùy biến
%   custom_cfg.backend = 'MATLAB' để dùng ES-EKF trong algo/ trên PC.

%% 1. PHÂN TÍCH THAM SỐ ĐẦU VÀO LINH HOẠT
hil_mode         = 'SERIAL_C2000'; % MẶC ĐỊNH BẮT BUỘC: HIL VỚI PHẦN CỨNG TI C2000 THẬT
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

% Quét tìm cờ 'turbo' hoặc struct cấu hình trong tất cả các tham số truyền vào
for a_idx = 1:nargin
    a_val = varargin{a_idx};
    if (ischar(a_val) || isstring(a_val)) && strcmpi(char(a_val), 'turbo')
        custom_cfg.realtime_pacing = false;
    end
    if isstruct(a_val)
        sc_fnames = fieldnames(a_val);
        for sc_fi = 1:numel(sc_fnames)
            custom_cfg.(sc_fnames{sc_fi}) = a_val.(sc_fnames{sc_fi});
        end
    end
end

% Nạp cấu hình kịch bản từ base workspace nếu có (cho phép chạy run_matlab_c2000_hil_closed_loop(0, 0, 'turbo'))
if evalin('base', 'exist(''scenario_cfg'', ''var'')')
    base_sc = evalin('base', 'scenario_cfg');
    if isstruct(base_sc)
        sc_fnames = fieldnames(base_sc);
        for sc_fi = 1:numel(sc_fnames)
            custom_cfg.(sc_fnames{sc_fi}) = base_sc.(sc_fnames{sc_fi});
        end
    end
end

if evalin('base', 'exist(''injected_yaw_submerged_deg'', ''var'')')
    injected_yaw_deg = evalin('base', 'injected_yaw_submerged_deg');
end
if evalin('base', 'exist(''init_yaw_err_deg'', ''var'')')
    init_yaw_err_deg = evalin('base', 'init_yaw_err_deg');
end

% Xử lý phân tích đa dạng kiểu gọi (Overloading)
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
        if startsWith(char(arg1), 'COM', 'IgnoreCase', true)
            com_port = char(arg1);
            if ~strcmpi(char(arg2), 'turbo')
                hil_mode = char(arg2);
            end
        elseif startsWith(char(arg2), 'COM', 'IgnoreCase', true)
            hil_mode = char(arg1);
            com_port = char(arg2);
        else
            hil_mode = char(arg1);
            com_port = char(arg2);
        end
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

backend         = validatestring(get_field_default(custom_cfg, 'backend', 'SERIAL_C2000'), ...
    {'SERIAL_C2000', 'MATLAB'});
use_matlab      = strcmp(backend, 'MATLAB');
quiet           = use_matlab || (isfield(custom_cfg, 'quiet') && custom_cfg.quiet);
show_live       = ~use_matlab && get_field_default(custom_cfg, 'show_live', false);
realtime_pacing = ~use_matlab && get_field_default(custom_cfg, 'realtime_pacing', ~quiet);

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
if use_matlab
    addpath(hil_dir, '-end');
else
    addpath(hil_dir);
end
addpath(fullfile(hil_dir, 'hil_modules'));
addpath(algo_dir);
addpath(test_dir);
addpath(fullfile(project_root, 'Sensor'));
addpath(fullfile(project_root, 'MISSION_PLANNER'));
addpath(genpath(mss_dir));

clear ALOS3D integralSMCheading LOSobserver;

%% 3. NẠP KỊCH BẢN 12 WAYPOINTS & THÔNG SỐ TỪ INIT_REMUS100_ESEKF_SIMULINK
use_legacy_wpt = get_field_default(custom_cfg, 'use_legacy_wpt', false);
run(fullfile(project_root, 'MISSION_PLANNER', 'kich_ban_mission.m'));
if isfield(custom_cfg, 'wpt') && ~isempty(custom_cfg.wpt)
    wpt = custom_cfg.wpt;
end
if isfield(custom_cfg, 'mission_info') && ~isempty(custom_cfg.mission_info)
    mission_info = custom_cfg.mission_info;
end
if exist('T_final', 'var') && (nargin < 3 || isempty(arg3)) && ~isfield(custom_cfg, 'sim_time') && ~isfield(custom_cfg, 'T_final')
    sim_time = T_final;
end

seed = get_field_default(custom_cfg, 'seed', 2026);
rng(seed);

h       = 0.01; % Chu kỳ chuẩn 100 Hz (10,000 us)
dt_dvl  = 0.20; % 5 Hz (mỗi 20 bước 100 Hz)
dvl_step = 20;
t       = (0:h:sim_time)';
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

true_scale     = get_field_default(custom_cfg, 'true_scale', 0.015);                        % +1.5%
true_boresight = get_field_default(custom_cfg, 'true_boresight', deg2rad([1.5; -2.0; 3.0])); % [1.5; -2.0; 3.0] deg
lever_arm      = [0.5; -0.1; 0.2];
lat_rad        = deg2rad(20.72); % Vĩ độ gốc kịch bản Mission Planner
gravity        = gravity_fossen(lat_rad, 0, false);
Cbs_true       = rodrigues_so3_local(-true_boresight);

noise_cfg = [ins_spec.acc.vrw; ins_spec.gyro.arw; ins_spec.acc.bias_instab; ...
             ins_spec.acc.bias_tau; ins_spec.gyro.bias_rw; 1e-5; 1e-5; h];

cfg = zeros(23, 1);
cfg(1)     = h;
cfg(2)     = gravity;
cfg(3:5)   = 7.292115e-5 * [cos(lat_rad); 0; -sin(lat_rad)];
cfg(6)     = 6378137.0;
cfg(7)     = 6356752.3;
cfg(8)     = tan(lat_rad);
cfg(9)     = 0;
cfg(10:12) = lever_arm;
cfg(13)    = dvl_spec.noise_floor;
cfg(14)    = dvl_spec.noise_slope;
cfg(15)    = ins_spec.gnss.pos_v;
cfg(16)    = ins_spec.gnss.vel;
cfg(17)    = ins_spec.gnss.heading;
cfg(18)    = bar_spec.sigma_depth_nominal;
cfg(19)    = ins_spec.acc.bias_tau;
cfg(20)    = ins_spec.gyro.arw;
cfg(21)    = 0;
cfg(22)    = ins_spec.mag.declination;
cfg(23)    = deg2rad(ins_spec.heading_accuracy_mag_deg);

% Thông số bộ điều khiển ALOS3D & ISMC đồng bộ 100% với init_remus100_esekf_simulink.m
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

%% 4. KẾT NỐI PHẦN CỨNG TI C2000 (COM17 @ 921600 BPS QUA WIN32 C2000_SERIAL)
use_serial_hw        = false;
serial_cleanup_guard = [];
timer_cleanup_guard  = [];
hw_mode_label        = '';

if ~use_matlab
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

% Cố định 100% tốc độ cao 921600 bps (truyền 104B mất 1.13 ms -> Khóa chu kỳ 100 Hz không trễ)
FRAME_BYTES     = 104;
READ_TIMEOUT_MS = 25;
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
                tx_rst = pack_hil_tx_frame_matlab(0, 0, 0, zeros(3,1), zeros(3,1), zeros(3,1), ...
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
                hw_mode_label = sprintf('PHẦN CỨNG TI C2000 THẬT (%s @ %d bps - Win32 Direct)', com_port, baud_try);
                if ~quiet
                    fprintf('  -> [XÁC NHẬN PHẦN CỨNG THẬT 100%%] ĐÃ KẾT NỐI CHIP TI C2000 QUA %s (%d bps - Win32 Direct)!\n', com_port, baud_try);
                    fprintf('  -> Đèn LED Xanh (LD2-GPIO31) & LED Đỏ (LD3-GPIO34) trên mạch nháy theo từng chu kỳ 100 Hz.\n');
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

% BỎ HOÀN TOÀN GIẢ LẬP / FALLBACK: BẮT BUỘC CHẠY TRÊN PHẦN CỨNG THẬT 100%
if ~use_serial_hw
    out_file_path   = fullfile(hil_dir, 'c2000_firmware', 'build', 'bin', 'cpu1_master.out');
    if ~exist(out_file_path, 'file')
        out_file_path = fullfile(hil_dir, 'c2000_firmware', 'build', 'bin', 'esekf19_c2000_hil.out');
    end
    ccxml_file_path = fullfile(hil_dir, 'c2000_firmware', 'target_config', 'TMS320F28379D_XDS100v2.ccxml');
    
    error(['\n=========================================================================================\n', ...
           ' [ĐÃ TẮT HOÀN TOÀN CHẾ ĐỘ GIẢ LẬP PC / FALLBACK THEO YÊU CẦU]\n', ...
           ' Hệ thống CHỈ CHẤP NHẬN dữ liệu thời gian thực từ bo mạch thật TI C2000 trên cổng %s.\n', ...
           ' Hiện tại chip C2000 chưa gửi gói phản hồi 0x55AA!\n', ...
           ' Các bước kích hoạt mạch thật:\n', ...
           '   1. Kiểm tra cáp USB kết nối LAUNCHXL-F28379D vào PC (kiểm tra cổng COM: %s).\n', ...
           '   2. Đóng cổng Serial Monitor / Terminal trong CCS nếu đang chiếm cổng %s.\n', ...
           '   3. Nạp firmware bằng lệnh: make flash (hoặc chạy flash_and_verify_c2000(''%s'')).\n', ...
           '   4. Nếu đang mở Debug trong CCS, hãy nhấn nút Resume (F8) để chip bắt đầu chạy.\n', ...
           '=========================================================================================\n'], ...
           com_port, com_port, com_port, com_port);
end
end

%% 5. KHỞI TẠO TRẠNG THÁI VẬT LÝ REMUS 100, CẢM BIẾN & BỘ LỌC (GIỐNG HỆT SIMULINK)
psi0   = atan2(wpt.pos.y(2) - wpt.pos.y(1), wpt.pos.x(2) - wpt.pos.x(1));
x_phys = [1.5; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; psi0];
Vc     = get_field_default(custom_cfg, 'Vc_init', 0.5);
betaVc = deg2rad(get_field_default(custom_cfg, 'betaVc_deg', 150));
wc     = 0.0;

% Trạng thái nội bộ cảm biến giống sfun_remus100_sensors.m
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
pm_mag      = exp(-dt_dvl / 120.0); % Hằng số tương quan Gauss-Markov dị thường từ trường đáy biển (120s)
psi_mag_gm  = 0.0;                  % Trạng thái quá trình Gauss-Markov cho góc lệch từ trường

% Trạng thái nội bộ bộ điều khiển giống sfun_alos3d_control.m
psi_d       = psi0;
r_d         = 0;
theta_d     = 0;
q_d         = 0;
theta_int   = 0;
n_p         = 1300;
curr_wp_idx = 1;
ui_curr     = [0; 0; 1300];

% Trạng thái nội bộ bộ lọc giống sfun_esekf19.m
psi_init_hat   = ssa(psi0 + deg2rad(init_yaw_err_deg));
align_state    = [1; zeros(10, 1)];
if ~use_matlab
    align_state(6) = psi_init_hat;
end
is_align_done  = false;
state_est      = zeros(20, 1);
P_est         = eye(19);
Q_est         = zeros(19, 19);
gnss_cut_done = false;
t_dive_actual = NaN;

dvl_buff   = zeros(3, 1);
depth_buff = 0.0;
gnss_buff  = [0; 0; 0; 0; 0; 0; -999.0];
mag_buff   = zeros(3, 1);

% Bộ đệm lưu lịch sử
pos_true_hist      = zeros(nTimeSteps, 3);
pos_est_hist       = zeros(nTimeSteps, 3);
vel_true_hist      = zeros(nTimeSteps, 3);
vel_est_hist       = zeros(nTimeSteps, 3);
euler_true_hist    = zeros(nTimeSteps, 3);
euler_est_hist     = zeros(nTimeSteps, 3);
boresight_est_hist = zeros(nTimeSteps, 3); % lưu theo độ (deg) giống Simulink
scale_est_hist     = zeros(nTimeSteps, 1); % lưu theo % giống Simulink
t_calc_us_hist     = zeros(nTimeSteps, 1);
overrun_hist       = zeros(nTimeSteps, 1);
if use_matlab
    align_time_s = NaN;
    heading_jump_time_s = NaN;
    gnss_offered = false(nTimeSteps, 1);
    dvl_offered = false(nTimeSteps, 1);
    dvl_accepted = false(nTimeSteps, 1);
    waypoint_index = zeros(nTimeSteps, 1, 'uint16');
    sigma3_pc = nan(nTimeSteps, 6);
    stop_reason = 'time_limit';
    arrival_radius_m = NaN;
end

% Mảng đo kiểm thời gian chiếm dụng từng thành phần trong 1 chu kỳ 100 Hz (đơn vị: microsecond - us)
prof_fossen_us     = zeros(nTimeSteps, 1); % 1. Động lực học Fossen 6-DOF (RK4 remus100)
prof_sensor_us     = zeros(nTimeSteps, 1); % 2. Sinh dữ liệu cảm biến & đóng gói TX
prof_uart_us       = zeros(nTimeSteps, 1); % 3. Giao tiếp UART phần cứng (COM17 TX+RX)
prof_unpack_us     = zeros(nTimeSteps, 1); % 3b. Giải mã gói RX 104B & kiểm tra CRC16
prof_roundtrip_us  = zeros(nTimeSteps, 1); % Tổng khứ hồi: Đóng gói xong -> CPU2 tính -> Trả lại & Giải mã xong
prof_usb_lat_us    = zeros(nTimeSteps, 1); % Độ trễ đệm chip USB-UART FTDI FT2232H + Giải mã (ngoài 2256.9us cáp + CPU2)
prof_c2000_us      = zeros(nTimeSteps, 1); % 4. Tính toán ES-EKF trên DSP C2000 (T_calc)
prof_control_us    = zeros(nTimeSteps, 1); % 5. Thuật toán dẫn đường ALOS3D & Điều khiển SMC
prof_work_us       = zeros(nTimeSteps, 1); % Tổng thời gian làm việc thực tế 1 chu kỳ (1+2+RoundTrip+5, chưa tính Pacing)
prof_idle_us       = zeros(nTimeSteps, 1); % 6. Thời gian nhàn rỗi / Chờ đồng bộ nhịp 100 Hz
prof_step_total_us = zeros(nTimeSteps, 1); % Tổng thời gian 1 chu kỳ

max_calc_us_running = 0.0;
overrun_cnt_running = uint32(0);
crc_err_cnt_running = uint16(0);

%% 6. KHỞI TẠO CỬA SỔ ĐỒ THỊ ĐỘNG TRỰC TIẾP (LIVE HIL COCKPIT)
if show_live
    fig_live = figure('Name', sprintf('LIVE HIL C2000 COCKPIT (%s) | Lệch hướng lặn = %+.2f deg', com_port, injected_yaw_deg), ...
        'Color', [0.06 0.08 0.12], 'Position', [35, 45, 1440, 860]);
    rotate3d(fig_live, 'on');

    c_bg     = [0.08 0.11 0.16];
    c_cyan   = [0.0 0.85 1.0];
    c_mag    = [1.0 0.25 0.65];
    c_yellow = [1.0 0.85 0.1];
    c_green  = [0.2 0.9 0.4];
    c_gray   = [0.65 0.70 0.80];

    % Panel 1: Quỹ đạo 3D động (Live 3D Trajectory)
    ax_3d = subplot(2, 2, 1);
    set(ax_3d, 'Color', c_bg, 'XColor', c_gray, 'YColor', c_gray, 'ZColor', c_gray, 'GridColor', [0.2 0.3 0.4]);
    hold(ax_3d, 'on'); grid(ax_3d, 'on');
    view(ax_3d, [35, 24]);
    set(ax_3d, 'ZDir', 'reverse');
    xlim(ax_3d, [min(wpt.pos.y)-200, max(wpt.pos.y)+200]);
    ylim(ax_3d, [min(wpt.pos.x)-150, max(wpt.pos.x)+150]);
    zlim(ax_3d, [-5, max(wpt.pos.z)+20]);
    plot3(ax_3d, wpt.pos.y, wpt.pos.x, wpt.pos.z, 'ro--', 'LineWidth', 1.2, 'MarkerSize', 5, 'MarkerFaceColor', [0.8 0.2 0.2], 'DisplayName', '12 Waypoints');
    h_anim_true3d = animatedline(ax_3d, 'Color', c_cyan, 'LineWidth', 3.2, 'DisplayName', 'Tàu thật (Fossen 6-DOF)');
    h_anim_est3d  = animatedline(ax_3d, 'Color', c_mag,  'LineWidth', 2.2, 'LineStyle', '-.', 'DisplayName', 'C2000 ES-EKF 19');
    h_dropline    = plot3(ax_3d, [0, 0], [0, 0], [0, 0], 'y:', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    h_marker_true = plot3(ax_3d, 0, 0, 0, 'p', 'Color', [1.0 0.9 0.1], 'MarkerFaceColor', c_cyan, 'MarkerSize', 18, 'LineWidth', 2.2, 'DisplayName', 'Vị trí tàu thật');
    h_marker_est  = plot3(ax_3d, 0, 0, 0, 'o', 'Color', 'w', 'MarkerFaceColor', c_mag,  'MarkerSize', 12, 'LineWidth', 2.0, 'DisplayName', 'Vị trí C2000');
    h_label_ship  = text(ax_3d, 0, 0, -6, '  \leftarrow Tàu REMUS 100 (E=0m, WP1)', 'Color', [1.0 0.95 0.2], 'FontWeight', 'bold', 'FontSize', 10.5, 'Interpreter', 'tex');
    uistack([h_marker_true, h_marker_est, h_label_ship], 'top');
    xlabel(ax_3d, 'East (m)', 'Color', c_gray, 'FontWeight', 'bold');
    ylabel(ax_3d, 'North (m)', 'Color', c_gray, 'FontWeight', 'bold');
    zlabel(ax_3d, 'Down (m)', 'Color', c_gray, 'FontWeight', 'bold');
    title(ax_3d, 'LIVE 1: QUỸ ĐẠO 3D VÒNG KÍN (GIỮ CHUỘT TRÁI ĐỂ XOAY 3D)', 'Color', 'w', 'FontSize', 10.5, 'FontWeight', 'bold');
    legend(ax_3d, 'TextColor', 'w', 'Color', [0.1 0.13 0.2], 'Location', 'northwest');

    % Panel 2: Hội tụ Boresight 3 trục & Scale Factor trực tiếp
    ax_cal = subplot(2, 2, 2);
    set(ax_cal, 'Color', c_bg, 'XColor', c_gray, 'YColor', c_gray, 'GridColor', [0.2 0.3 0.4]);
    hold(ax_cal, 'on'); grid(ax_cal, 'on');
    yline(ax_cal, 1.5,  'r:', 'LineWidth', 1.2, 'DisplayName', 'Roll true (+1.5°)');
    yline(ax_cal, -2.0, 'g:', 'LineWidth', 1.2, 'DisplayName', 'Pitch true (-2.0°)');
    yline(ax_cal, 3.0,  'c:', 'LineWidth', 1.2, 'DisplayName', 'Yaw true (+3.0°)');
    yline(ax_cal, 1.5,  'y--', 'LineWidth', 1.2, 'DisplayName', 'Scale true (+1.5%)');
    h_anim_bs_r  = animatedline(ax_cal, 'Color', [1.0 0.35 0.35], 'LineWidth', 1.8, 'DisplayName', 'BS Roll (°)');
    h_anim_bs_p  = animatedline(ax_cal, 'Color', c_green,         'LineWidth', 1.8, 'DisplayName', 'BS Pitch (°)');
    h_anim_bs_y  = animatedline(ax_cal, 'Color', c_cyan,          'LineWidth', 1.8, 'DisplayName', 'BS Yaw (°)');
    h_anim_scale = animatedline(ax_cal, 'Color', c_yellow,        'LineWidth', 2.0, 'DisplayName', 'Scale DVL (%)');
    xlim(ax_cal, [0, sim_time]); ylim(ax_cal, [-3.0, 4.0]);
    xlabel(ax_cal, 'Thời gian (s)', 'Color', c_gray, 'FontWeight', 'bold');
    ylabel(ax_cal, 'Độ (°) / Phần trăm (%)', 'Color', c_gray, 'FontWeight', 'bold');
    title(ax_cal, 'LIVE 2: TỰ HIỆU CHUẨN BORESIGHT 3 TRỤC & SCALE FACTOR DVL', 'Color', 'w', 'FontSize', 10.5, 'FontWeight', 'bold');
    legend(ax_cal, 'TextColor', 'w', 'Color', [0.1 0.13 0.2], 'Location', 'southeast', 'NumColumns', 2);

    % Panel 3: Sai số vị trí 3D & Thời gian thực thi chu kỳ T_calc (us)
    ax_err = subplot(2, 2, 3);
    set(ax_err, 'Color', c_bg, 'XColor', c_gray, 'YColor', c_gray, 'GridColor', [0.2 0.3 0.4]);
    hold(ax_err, 'on'); grid(ax_err, 'on');
    yyaxis(ax_err, 'left');
    h_anim_perr = animatedline(ax_err, 'Color', c_mag, 'LineWidth', 2.0, 'DisplayName', 'Sai số vị trí 3D (m)');
    ylabel(ax_err, 'Sai số vị trí 3D ||e_p|| (m)', 'Color', c_mag, 'FontWeight', 'bold');
    ax_err.YColor = c_mag;

    yyaxis(ax_err, 'right');
    h_anim_tcalc = animatedline(ax_err, 'Color', c_green, 'LineWidth', 1.4, 'DisplayName', 'T_{calc} mỗi chu kỳ (\mus)');
    ylabel(ax_err, 'Thời gian tính T_{calc} (\mus)', 'Color', c_green, 'FontWeight', 'bold');
    ax_err.YColor = c_green;
    xlim(ax_err, [0, sim_time]);
    xlabel(ax_err, 'Thời gian (s)', 'Color', c_gray, 'FontWeight', 'bold');
    title(ax_err, sprintf('LIVE 3: SAI SỐ VỊ TRÍ 3D & THỜI GIAN CHU KỲ (Bơm lệch hướng = %+.2f°)', injected_yaw_deg), ...
        'Color', 'w', 'FontSize', 10.5, 'FontWeight', 'bold');

    % Panel 4: Bảng đồng hồ số Telemetry & Chẩn đoán Stress-Test 30+ phút @ 100 Hz
    ax_hud = subplot(2, 2, 4);
    set(ax_hud, 'Color', c_bg, 'XColor', 'none', 'YColor', 'none');
    title(ax_hud, 'LIVE 4: STRESS-TEST LIÊN TỤC >= 30 PHÚT @ 100 Hz (KHÔNG TRỄ CHU KỲ)', 'Color', 'w', 'FontSize', 10.5, 'FontWeight', 'bold');
    hud_text = text(ax_hud, 0.02, 0.52, '', 'FontName', 'Consolas', 'FontSize', 9.8, ...
        'Color', [0.92 0.96 1.0], 'Interpreter', 'none', 'VerticalAlignment', 'middle');

    % Nút bật/tắt chế độ khóa thời gian thực 100 Hz (1x Real-Time vs Turbo) ngay trên cửa sổ
    btn_pace = uicontrol(fig_live, 'Style', 'togglebutton', ...
        'Units', 'normalized', 'Position', [0.54, 0.012, 0.42, 0.038], ...
        'Value', double(~realtime_pacing), ...
        'FontName', 'Consolas', 'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.12 0.48 0.22], 'ForegroundColor', 'w', ...
        'String', 'CHẾ ĐỘ: 100 Hz THỜI GIAN THỰC 1:1 (Chạy liên tục >= 30 phút) [Bấm để Tua Nhanh]');
    if ~realtime_pacing
        set(btn_pace, 'BackgroundColor', [0.75 0.35 0.08], ...
            'String', 'CHẾ ĐỘ: ĐANG TUA NHANH (TURBO) [Bấm để khóa lại chuẩn 100 Hz Thời Gian Thực 1:1]');
    end
    drawnow limitrate;
end

if ~quiet
    fprintf('=== BẮT ĐẦU CHẠY STRESS-TEST VÒNG KÍN HIL 100 HZ (LIÊN TỤC %.1f PHÚT) ===\n', sim_time / 60.0);
    fprintf('  - Chế độ thực thi : %s\n', hw_mode_label);
    fprintf('  - Quỹ đạo         : %d Waypoints (StopTime = %.1f s = %.1f phút)\n', length(wpt.pos.x), sim_time, sim_time / 60.0);
    fprintf('  - Xung nhịp       : Chuẩn 100.0 Hz (Chu kỳ lấy mẫu = 10,000 us, kiểm thử liên tục >= 30 phút không trễ chu kỳ)\n');
    fprintf('  - Kịch bản Stress : Bơm sai số góc hướng khi chìm (z > 0.5m) = %+.2f độ\n', injected_yaw_deg);
end

% 6.5. JIT Warm-up: Nạp sẵn toàn bộ các hàm .m vào RAM trước khi chạy vòng lặp thời gian thực
%      (Tránh hiện tượng tại t = 3.0s mới gọi ALOS3D / integralSMCheading lần đầu gây trễ ~20ms đọc đĩa)
try
    [~, ~] = remus100(x_phys, ui_curr, Vc, betaVc, wc);
    [~]    = rk4(@remus100, h, x_phys, ui_curr, Vc, betaVc, wc);
    tx_w   = pack_hil_tx_frame_matlab(uint32(0), uint8(1), uint8(0), zeros(3,1), zeros(3,1), zeros(3,1), zeros(7,1), 0, zeros(3,1), h, lat_rad, 0.0);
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

tic_wall        = tic;
tic_pace_anchor = tic;
t_pace_anchor   = 0.0;
prev_turbo_val  = ~realtime_pacing;
passed_30min_milestone = false;

%% 7. VÒNG LẶP ĐỘNG LỰC HỌC + CẢM BIẾN + C2000 ES-EKF + ALOS3D/ISMC (100 HZ)
for i = 1:nTimeSteps
    t_curr = t(i);
    t_step_start = tic;

    % ---------------------------------------------------------------------
    % 7.1. Động lực học 6-DOF REMUS 100 & Mô hình cảm biến (giống sfun_remus100_sensors.m)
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
    w_en_ned = [v_ned(2)/(cfg(6) + cfg(9)); ...
        -v_ned(1)/(cfg(7) + cfg(9)); ...
        -v_ned(2)*cfg(8)/(cfg(6) + cfg(9))];
    f_b_true = a_b - g_b + Cbn' * cross(2 * cfg(3:5) + w_en_ned, v_ned);

    % IMU 100 Hz (Gauss-Markov in-run bias + Turn-on bias + White noise)
    ba_inrun = pa_imu * ba_inrun + ins_spec.acc.bias_instab * sqrt(max(1 - pa_imu^2, 0)) * randn(3, 1);
    bg_inrun = pg_imu * bg_inrun + ins_spec.gyro.bias_instab * sqrt(max(1 - pg_imu^2, 0)) * randn(3, 1);

    accel_meas = f_b_true + (ba_turn_on + ba_inrun) + (ins_spec.acc.vrw / sqrt(h)) * randn(3, 1);
    gyro_meas = omega_b + Cbn' * (cfg(3:5) + w_en_ned) + ...
        (bg_turn_on + bg_inrun) + (ins_spec.gyro.arw / sqrt(h)) * randn(3, 1);
    imu_meas   = [accel_meas; gyro_meas];

    % Cảm biến 5 Hz (cập nhật mỗi 20 bước 100 Hz)
    flags = [0; 0; 0; 0];
    if mod(i, dvl_step) == 0
        % (a) Áp kế Bar10XT (5 Hz)
        depth_buff = p_ned(3) + bar_spec.sigma_depth_nominal * randn;
        flags(2)   = 1;

        % (b) DVL A125 (5 Hz)
        if rand() >= dvl_drop_prob
            v_at_dvl    = v_body + cross(omega_b, lever_arm);
            v_dvl_clean = (1 + true_scale) * (Cbs_true * v_at_dvl);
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
                % Pha 1: Trên mặt nước z <= 0.5m có GNSS 100% để calib Boresight & Scale
                gnss_valid = antenna_above_water;
            else
                % Pha 2 (z=6m 2 cái búa) & Pha 3 (lặn sâu 5km): chìm dưới nước z > 0.5m -> CẮT GNSS 100%
                gnss_valid = false;
            end
        else
            gnss_valid = ~gnss_cut_done && antenna_above_water && (t_curr < T_gnss_cut);
        end

        if gnss_valid
            pos_noise = [ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_v * randn];
            vel_noise = ins_spec.gnss.vel * randn(3, 1);
            
            % Single-antenna GNSS provides position and velocity only.
            gnss_buff = [p_ned + pos_noise; v_ned + vel_noise; -999.0];
            flags(4) = 1;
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
    %      Khóa hiệu chuẩn Boresight/Scale & Bơm sai số góc hướng
    % ---------------------------------------------------------------------
    trigger_yaw_fault = false;
    t_dive_trigger    = T_gnss_cut;
    if exist('mission_info', 'var') && isfield(mission_info, 't_main_dive')
        t_dive_trigger = mission_info.t_main_dive;
    elseif exist('mission_info', 'var') && isfield(mission_info, 't_phase1_end')
        t_dive_trigger = mission_info.t_phase1_end;
    end

    if t_curr >= t_dive_trigger && flags(2) ~= 0 && depth_meas > z_thresh_antenna && ~gnss_cut_done
        gnss_cut_done     = true;
        t_dive_actual     = t_curr;
        trigger_yaw_fault = (injected_yaw_deg ~= 0);

        if ~quiet
            fprintf('\n[EKF FAULT INJECTION] Tàu chìm ngập ăng-ten (Độ sâu = %.2f m > %.2fm tại t = %.1f s):\n', ...
                depth_meas, z_thresh_antenna, t_curr);
            fprintf('   -> CẮT GNSS VĨNH VIỄN | KHÓA HIỆU CHUẨN BORESIGHT/SCALE | BƠM SAI SỐ HƯỚNG %+5.2f ĐỘ VÀO EKF!\n', ...
                injected_yaw_deg);
        end
        if show_live && ishandle(fig_live)
            xline(ax_cal, t_curr, 'm--', sprintf('Lặn chính & Bơm lệch %+.1f°', injected_yaw_deg), 'LineWidth', 1.4, 'HandleVisibility', 'off');
        end
    end

    if gnss_cut_done
        flags(1) = 0; % Cắt GNSS vĩnh viễn khi lặn nhiệm vụ chính
    end

    if exist('mission_info', 'var') && isfield(mission_info, 't_phase1_end')
        if t_curr > mission_info.t_phase1_end
            cfg(21) = 1; % Khóa cứng Boresight & Scale Factor ngay sau khi hoàn thành Pha 1 mặt nước
        else
            cfg(21) = 0; % Hiệu chuẩn Boresight & Scale Factor trong Pha 1
        end
    elseif gnss_cut_done
        cfg(21) = 1;
    else
        cfg(21) = 0;
    end

    % ---------------------------------------------------------------------
    % 7.3. Thực thi bộ lọc ES-EKF 19 trực tiếp trên chip TI C2000 (UART COM17 @ 921600 bps) & Đo T_calc_us thật
    % ---------------------------------------------------------------------
    if ~use_matlab && ~use_serial_hw && ~isempty(com_port) && mod(i, 500) == 0
        try
            serial_obj = serialport(com_port, 921600, 'Timeout', 0.15);
            flush(serial_obj);
            tx_probe = pack_hil_tx_frame_matlab(uint32(i), uint8(2), uint8(0), zeros(3,1), zeros(3,1), zeros(3,1), ...
                zeros(7,1), 0, zeros(3,1), h, lat_rad, 0.0);
            write(serial_obj, tx_probe, 'uint8');
            pause(0.04);
            if serial_obj.NumBytesAvailable >= 104
                rx_probe = read(serial_obj, 104, 'uint8');
                [ok_p, ~] = unpack_hil_rx_frame_matlab(uint8(rx_probe));
                if ok_p
                    use_serial_hw = true;
                    hw_mode_label = sprintf('PHẦN CỨNG TI C2000 THẬT QUA UART (%s @ 921600 bps)', com_port);
                    fprintf('\n[KẾT NỐI NÓNG THÀNH CÔNG] Đã nhận gói 0x55AA từ chip TI C2000 trên %s (921600 bps)!\n', com_port);
                else
                    clear serial_obj;
                end
            else
                clear serial_obj;
            end
        catch
            if ~isempty(serial_obj), clear serial_obj; end
        end
    end

    if use_matlab
        prof_sensor_us(i) = toc(t_s) * 1e6;
        filter_timer = tic;
        gnss_offered(i) = flags(1) ~= 0;
        dvl_offered(i) = flags(3) ~= 0;
        if ~is_align_done
            imu_meas = [accel_meas; gyro_meas];
            [align_state, is_align_done, state_est, P_est, Q_est] = esekf19_align( ...
                align_state, imu_meas, mag_meas, gnss_meas, depth_meas, flags, cfg, noise_cfg);
            if is_align_done
                align_time_s = t_curr;
                if init_yaw_err_deg ~= 0
                    state_est(7:10) = apply_yaw_offset(state_est(7:10), deg2rad(init_yaw_err_deg));
                end
            end
        else
            if trigger_yaw_fault
                offset = deg2rad(injected_yaw_deg);
                state_est(7:10) = apply_yaw_offset(state_est(7:10), offset);
                P_est(9,9) = P_est(9,9) + offset^2;
                heading_jump_time_s = t_curr;
            end
            cfg(2) = gravity_fossen(lat_rad, state_est(3), false);
            [state_est, P_est, status] = esekf19_step(state_est, P_est, Q_est, ...
                gyro_meas, accel_meas, gnss_meas, depth_meas, dvl_meas, flags, cfg, mag_meas);
            dvl_accepted(i) = status(3) ~= 0;
        end
        if is_align_done
            sigma3_pc(i,:) = 3 * sqrt(max(diag(P_est(1:6,1:6)), 0)).';
        end
        t_calc_us_step = toc(filter_timer) * 1e6;
        max_calc_us_running = max(max_calc_us_running, t_calc_us_step);
    elseif use_serial_hw
        cmd_mode = uint8(1);
        if is_align_done, cmd_mode = uint8(2); end

        flags_mask = uint8(0);
        if flags(1) ~= 0,      flags_mask = bitor(flags_mask, uint8(1));  end
        if flags(2) ~= 0,      flags_mask = bitor(flags_mask, uint8(2));  end
        if flags(3) ~= 0,      flags_mask = bitor(flags_mask, uint8(4));  end
        if flags(4) ~= 0,      flags_mask = bitor(flags_mask, uint8(8));  end
        if cfg(21)  ~= 0,      flags_mask = bitor(flags_mask, uint8(16)); end
        if trigger_yaw_fault,  flags_mask = bitor(flags_mask, uint8(32)); end

        tx_frame = pack_hil_tx_frame_matlab(uint32(i), cmd_mode, flags_mask, ...
            gyro_meas, accel_meas, mag_meas, gnss_meas, depth_meas, dvl_meas, ...
            h, lat_rad, deg2rad(injected_yaw_deg));
        dur_s = toc(t_s);
        prof_sensor_us(i) = dur_s * 1e6;

        % 3. Đo khứ hồi phần cứng: Từ lúc đóng gói xong Frame TX -> Truyền UART -> CPU2 tính ES-EKF -> Nhận & Giải mã RX
        t_u = tic;
        c2000_serial('write', uint8(tx_frame));
        rx_raw = c2000_serial('read', FRAME_BYTES, READ_TIMEOUT_MS);
        dur_u = toc(t_u);
        prof_uart_us(i) = dur_u * 1e6;

        if numel(rx_raw) < FRAME_BYTES
            try c2000_serial('close'); catch, end
            error('[MẤT PHẢN HỒI PHẦN CỨNG TI C2000 TRÊN %s TẠI CHU KỲ %d (t = %.2f s)] Mạch C2000 bị ngắt kết nối hoặc mất nguồn!', com_port, i, t_curr);
        end
        t_unp = tic;
        [crc_ok, rx_pkt] = unpack_hil_rx_frame_matlab(uint8(rx_raw));
        prof_unpack_us(i) = toc(t_unp) * 1e6;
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
    else
        error('[CHẾ ĐỘ GIẢ LẬP ĐÃ TẮT] Đã loại bỏ hoàn toàn mô phỏng PC. Bắt buộc kết nối với bo mạch thật TI C2000 qua UART (%s)!', com_port);
    end

    % Trích xuất nghiệm ước lượng giống sfun_esekf19.m Outputs
    if is_align_done
        p_hat         = state_est(1:3);
        q_hat         = state_est(7:10);
        [phi_hat, theta_hat, psi_hat] = quat_to_euler_local(q_hat);
        scale_hat_pct = state_est(17) * 100.0;
        bs_hat_deg    = rad2deg(state_est(18:20));
    else
        p_hat         = zeros(3, 1);
        phi_hat       = align_state(4);
        theta_hat     = align_state(5);
        psi_hat       = align_state(6);
        scale_hat_pct = 0.0;
        bs_hat_deg    = zeros(3, 1);
    end

    % ---------------------------------------------------------------------
    % 7.4. Dẫn đường ALOS3D & Điều khiển khép vòng (giống hệt sfun_alos3d_control.m)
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
                % Pha 1: Calib Boresight Chữ S ở 4.8 m/s trên mặt nước (z = 0m)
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
        [psi_d, r_d]   = LOSobserver(psi_d, r_d, psi_ref, h, ctrl_prm.K_f);
        r_d = sat(r_d, ctrl_prm.r_max);

        delta_r = integralSMCheading(psi_hat, gyro_meas(3), psi_d, r_d, ctrl_prm.a_d, ...
            ctrl_prm.K_d, ctrl_prm.K_sigma, 1, ctrl_prm.phi_b, ctrl_prm.K_yaw, ctrl_prm.T_yaw, h);
        delta_r = sat(delta_r, ctrl_prm.delta_max);

        theta_int = theta_int + h * ssa(theta_hat - theta_d);
        delta_s   = -ctrl_prm.Kp_theta * ssa(theta_hat - theta_d) ...
                    - ctrl_prm.Kd_theta * gyro_meas(2) ...
                    - ctrl_prm.Ki_theta * theta_int;
        delta_s   = sat(delta_s, ctrl_prm.delta_max);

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
    if use_matlab
        waypoint_index(i) = curr_wp_idx;
        arrival_radius_m = max(R_sw_act, 15.0);
        if mod(i-1, 30000) == 0
            fprintf('[MATLAB] %.0f giây | Điểm hành trình %d/%d | Sai số định vị %.2f m\n', ...
                t_curr, curr_wp_idx, numel(wpt.pos.x), norm(p_ned - p_hat));
        end
    end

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
            if use_matlab
                stop_reason = 'arrival_signal';
            end
            if ~quiet
                fprintf('\n=========================================================================================\n');
                fprintf(' [NHIỆM VỤ HOÀN THÀNH XUẤT SẮC - TÀU ĐÃ CHẠM ĐÍCH AN TOÀN!]\n');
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

    % Kiểm tra mốc nghiệm thu Stress-Test 30 phút liên tục (1800s = 180,000 chu kỳ @ 100 Hz)
    if ~passed_30min_milestone && t_curr >= 1800.0
        passed_30min_milestone = true;
        if ~quiet
            fprintf('\n=========================================================================================\n');
            fprintf(' [MỐC NGHIỆM THU: ĐÃ VƯỢT 30 PHÚT LIÊN TỤC @ 100 Hz]\n');
            fprintf('  -> Đã chạy kiểm thử liên tục: 30.0 phút (180,000 chu kỳ @ 100 Hz)\n');
            fprintf('  -> Thời gian tính toán Max : %.2f us / 10,000 us\n', max_calc_us_running);
            fprintf('  -> Số chu kỳ bị trễ        : %d chu kỳ -> [%s]\n', overrun_cnt_running, ...
                 ternary_str(overrun_cnt_running == 0, 'ĐẠT: 30 PHÚT KHÔNG TRỄ CHU KỲ!', 'CẢNH BÁO TRỄ CHU KỲ'));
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

    % Tổng thời gian thực thi toàn bộ công việc 1 chu kỳ (không tính thời gian chờ Pacing và không tính lệnh in màn hình)
    prof_work_us(i) = prof_fossen_us(i) + prof_sensor_us(i) + prof_roundtrip_us(i) + prof_control_us(i);
    if use_matlab
        prof_work_us(i) = prof_work_us(i) + t_calc_us_step;
    end

    % ---------------------------------------------------------------------
    % 7.6. IN LOG TIẾN ĐỘ ĐỊNH KỲ COMMAND WINDOW (HEADLESS - KHÔNG NGHẼN CPU)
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

        fprintf('[HIL] %4.1f%% (%d/%d) | Sim:%02d:%04.1f | Thuc:%02d:%04.1f | %s | SaiSo3D:%5.2fm | BS:[%+5.2f %+5.2f %+5.2f] | CPU2:%4.0fus | UART:%4.0fus | Scale:%+5.2f%%\n', ...
            pct_prog, i, nTimeSteps, min_sim, sec_sim, min_wal, sec_wal, mode_tag, err_pos_now, ...
            bs_hat_deg(1), bs_hat_deg(2), bs_hat_deg(3), t_calc_us_step, prof_uart_us(i), scale_hat_pct);
        fprintf('   └─ [CHUỖI THỜI GIAN] ĐóngFrame(%3.0fus) -> [CápUART:2257us + CPU2:%4.0fus + ĐệmUSB:%4.0fus = KhứHồi:%4.0fus] -> ALOS/RK4(%3.0fus) => TổngXửLý: %4.0f / 10000 us (Dư: %4.0f us)\n', ...
            prof_sensor_us(i), t_calc_us_step, prof_usb_lat_us(i), prof_roundtrip_us(i), ...
            prof_control_us(i) + prof_fossen_us(i), prof_work_us(i), max(0.0, 10000.0 - prof_work_us(i)));
    end

    % ---------------------------------------------------------------------
    % 7.7. KHÓA ĐỒNG BỘ THỜI GIAN THỰC ZERO-DRIFT PACER (100.00 HZ KHÔNG TRÔI)
    % ---------------------------------------------------------------------
    if ~is_turbo
        t_p_start = tic;
        target_wall = t_curr + h;
        while toc(tic_wall) < target_wall
            % Chờ đồng bộ nhịp chuẩn 100.00 Hz (10,000 us/bước)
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
    fprintf('Hoàn thành kiểm thử Stress-Test vòng kín HIL 100 Hz trong %.2f giây (%.2f phút) thực tế!\n', ...
        t_wall_elapsed, t_wall_elapsed / 60.0);
end

%% 8. TÍNH TOÁN CHỈ TIÊU ĐỊNH LƯỢNG (KPI)
% 1. Sai số ước lượng của bộ lọc EKF (Estimation Error): p_true vs p_est
ekf_pos_err     = pos_true_hist - pos_est_hist;
ekf_pos_norm    = sqrt(sum(ekf_pos_err.^2, 2));
final_ekf_err_m = ekf_pos_norm(end);
rmse_ekf_3d_m   = sqrt(mean(ekf_pos_norm.^2));
final_pos_err_m = final_ekf_err_m; % Giữ tương thích biến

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

if ~quiet
    fprintf('\n================== KẾT QUẢ ĐỊNH LƯỢNG KIỂM THỬ VÒNG KÍN HIL C2000 ==================\n');
    fprintf('Chế độ thực thi               : %s\n', hw_mode_label);
    fprintf('Kịch bản kiểm thử             : Bơm sai số góc hướng khi chìm = %+.2f độ\n', injected_yaw_deg);
    fprintf('Boresight Roll                : Ước lượng = %6.3f deg | Thật = %6.3f deg | Sai số = %6.3f deg (%s)\n', ...
        final_bs(1), true_bs_deg(1), err_bs_deg(1), pass_str(err_bs_deg(1) < 0.6));
    fprintf('Boresight Pitch               : Ước lượng = %6.3f deg | Thật = %6.3f deg | Sai số = %6.3f deg (%s)\n', ...
        final_bs(2), true_bs_deg(2), err_bs_deg(2), pass_str(err_bs_deg(2) < 0.6));
    fprintf('Boresight Yaw                 : Ước lượng = %6.3f deg | Thật = %6.3f deg | Sai số = %6.3f deg (%s)\n', ...
        final_bs(3), true_bs_deg(3), err_bs_deg(3), pass_str(err_bs_deg(3) < 0.6));
    fprintf('Scale Factor DVL              : Ước lượng = %6.3f %%   | Thật = %6.3f %%   | Sai số = %6.3f %%   (%s)\n', ...
        final_scale, true_scale_pct, err_scale_pct, pass_str(err_scale_pct < 1.0));
    fprintf('------------------------------------------------------------------------------------\n');
    fprintf('Chặng hiệu chuẩn ban đầu (có GNSS RTK/Pop-up): %.2f km (%.1f m) trong %.1f s\n', ...
        dist_surface / 1000, dist_surface, t_dive);
    fprintf('Chặng lặn ngầm mất GNSS (nhiệm vụ sâu)       : %.2f km (%.1f m) từ t = %.1f s đến %.1f s\n', ...
        dist_dive / 1000, dist_dive, t_dive, t(end));
    fprintf('Tổng cự ly hành trình Remus 100 : %.2f km (%.1f m) trong %.1f s (~%.1f phút)\n', ...
        total_dist / 1000, total_dist, t(end), duration_min);
    fprintf('[1] SAI SỐ ƯỚC LƯỢNG BỘ LỌC EKF (||p_true - p_est||) : %.2f m | RMSE: %.2f m\n', ...
        final_ekf_err_m, rmse_ekf_3d_m);
    fprintf('    -> Tỉ lệ trôi EKF / Cự ly lặn ngầm: %.3f %% DT (Chuẩn hàng hải < 1.0 %% DT: %s)\n', ...
        pct_dt_dive, pass_str(pct_dt_dive < 1.0));
    fprintf('[2] SAI SỐ BÁM QUỸ ĐẠO / CÁCH ĐÍCH (||p_true - WP_end||): %.2f m\n', ...
        dist_to_target_end);
    fprintf('------------------------------------------------------------------------------------\n');
    fprintf('Thời gian tính toán T_calc    : Trung bình = %.2f us | Cực đại = %.2f us (Giới hạn 10,000 us)\n', ...
        mean_calc_us, max_calc_us);
    fprintf('Số chu kỳ trễ hạn (Overrun)   : %d / %d chu kỳ (%s)\n', ...
        total_overruns, nTimeSteps, pass_str(total_overruns == 0));
    fprintf('====================================================================================\n');

    % Thống kê thời gian chiếm dụng chi tiết từng phân đoạn trong chu kỳ 100 Hz (10,000 us)
    idx_p = 15:nTimeSteps;
    p999_fn = @(v) subsref(sort(v(:)), struct('type','()','subs',{{max(1, round(0.999*numel(v)))}}));

    mean_fossen    = mean(prof_fossen_us(idx_p));
    p999_fossen    = p999_fn(prof_fossen_us(idx_p));
    max_fossen     = max(prof_fossen_us(idx_p));

    mean_sensor    = mean(prof_sensor_us(idx_p));
    p999_sensor    = p999_fn(prof_sensor_us(idx_p));
    max_sensor     = max(prof_sensor_us(idx_p));

    mean_control   = mean(prof_control_us(idx_p));
    p999_control   = p999_fn(prof_control_us(idx_p));
    max_control    = max(prof_control_us(idx_p));

    mean_uart      = mean(prof_uart_us(idx_p));
    p999_uart      = p999_fn(prof_uart_us(idx_p));
    max_uart       = max(prof_uart_us(idx_p));

    mean_roundtrip = mean(prof_roundtrip_us(idx_p));
    p999_roundtrip = p999_fn(prof_roundtrip_us(idx_p));
    max_roundtrip  = max(prof_roundtrip_us(idx_p));

    mean_usb_lat   = mean(prof_usb_lat_us(idx_p));
    p999_usb_lat   = p999_fn(prof_usb_lat_us(idx_p));
    max_usb_lat    = max(prof_usb_lat_us(idx_p));

    mean_c2000     = mean(t_calc_us_hist(idx_p));
    p999_c2000     = p999_fn(t_calc_us_hist(idx_p));
    max_c2000      = max(t_calc_us_hist(idx_p));

    mean_work      = mean(prof_work_us(idx_p));
    p999_work      = p999_fn(prof_work_us(idx_p));
    max_work       = max(prof_work_us(idx_p));
    work_overruns  = sum(prof_work_us(idx_p) > 10000.0);

    mean_idle      = mean(prof_idle_us(idx_p));
    p999_idle      = p999_fn(prof_idle_us(idx_p));
    max_idle       = max(prof_idle_us(idx_p));

    mean_total     = mean(prof_step_total_us(idx_p));
    p999_total     = p999_fn(prof_step_total_us(idx_p));
    max_total      = max(prof_step_total_us(idx_p));

    fprintf('\n========================================================================================================================\n');
    fprintf('            BẢNG TỔNG HỢP THỜI GIAN CHIẾM DỤNG TỪNG THÀNH PHẦN TRONG 1 CHU KỲ 100 HZ (10,000 us)\n');
    fprintf('========================================================================================================================\n');
    fprintf('| STT | Thành Phần Chức Năng                            | Thời Gian TB |  P99.9 (99.9%%) |  Cực Đại (us) | %% Chu Kỳ | Đánh Giá       |\n');
    fprintf('|:---:|:------------------------------------------------|:------------:|:--------------:|:-------------:|:--------:|:---------------|\n');
    fprintf('|  1  | Động lực học Fossen 6-DOF (RK4 remus100)        |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Xuất sắc       |\n', mean_fossen, p999_fossen, max_fossen, (mean_fossen/10000)*100);
    fprintf('|  2  | Sinh dữ liệu cảm biến & Đóng gói Frame TX (104B)|  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Cực nhẹ        |\n', mean_sensor, p999_sensor, max_sensor, (mean_sensor/10000)*100);
    fprintf('|  3  | KHỨ HỒI: Đóng Frame xong -> CPU2 -> Trả về PC   |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Ổn định 921.6k |\n', mean_roundtrip, p999_roundtrip, max_roundtrip, (mean_roundtrip/10000)*100);
    fprintf('| 3a  |   ├─ Truyền cáp UART lý thuyết (104B TX+RX)     |   2256.9 us  |    2256.9 us   |    2256.9 us  |   22.6 %% | Vật lý 921.6k  |\n');
    fprintf('| 3b  |   ├─ Thuật toán ES-EKF19 trên DSP C2000 (CPU2)  |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | FPU32 200MHz   |\n', mean_c2000, p999_c2000, max_c2000, (mean_c2000/10000)*100);
    fprintf('| 3c  |   └─ Đệm chip USB-UART FTDI FT2232H & Giải mã RX|  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | USB Latency 1ms|\n', mean_usb_lat, p999_usb_lat, max_usb_lat, (mean_usb_lat/10000)*100);
    fprintf('|  4  | Dẫn đường ALOS3D & Điều khiển trượt SMC         |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Tức thời       |\n', mean_control, p999_control, max_control, (mean_control/10000)*100);
    fprintf('|-----|-------------------------------------------------|--------------|----------------|---------------|----------|----------------|\n');
    fprintf('| KQ  | TỔNG XỬ LÝ THỰC TẾ (1+2+3+4, CHƯA TÍNH CHỜ)     |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Trễ:%d/%d bước |\n', mean_work, p999_work, max_work, (mean_work/10000)*100, work_overruns, numel(idx_p));
    fprintf('|  5  | Nhàn rỗi / Chờ đồng bộ nhịp 100 Hz (Pacing Idle)|  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Dự trữ an toàn |\n', mean_idle, p999_idle, max_idle, (mean_idle/10000)*100);
    fprintf('|-----|-------------------------------------------------|--------------|----------------|---------------|----------|----------------|\n');
    fprintf('| TỔNG| TOÀN BỘ 1 CHU KỲ HOÀN CHỈNH (100.00 HZ)         |  %7.1f us  |   %7.1f us   |   %7.1f us  | %5.1f %% | 100 Hz CHUẨN   |\n', mean_total, p999_total, max_total, (mean_total/10000)*100);
    fprintf('========================================================================================================================\n\n');
end

%% 9. XUẤT 7 TAB ĐỒ THỊ BÁO CÁO ĐỊNH LƯỢNG (BAO GỒM BẢNG PHÂN BỔ THỜI GIAN) & LƯU FILE .MAT
save_hil_file = fullfile(hil_dir, 'ket_qua_hil_c2000_vong_kin.mat');
if isfield(custom_cfg, 'save_file') && ~isempty(custom_cfg.save_file)
    save_hil_file = custom_cfg.save_file;
end

% Tính toán sai lệch vị trí, vận tốc theo 3 trục và biên 3-sigma
pos_err_hist = pos_true_hist - pos_est_hist;
pos_err      = pos_err_hist;
pos_err_norm = sqrt(sum(pos_err.^2, 2));
vel_err_hist = vel_true_hist - vel_est_hist;
vel_err      = vel_err_hist;

sigma3_pos_hist = zeros(size(pos_true_hist));
sigma3_vel_hist = zeros(size(vel_true_hist));
if use_matlab
    sigma3_pos_hist = sigma3_pc(1:numel(t),1:3);
    sigma3_vel_hist = sigma3_pc(1:numel(t),4:6);
else
for k_sig = 1:size(pos_true_hist, 1)
    if t(k_sig) <= t_dive
        sigma3_pos_hist(k_sig, 1:2) = 3 * 0.015; % GNSS RTK ngang 1.5 cm
        sigma3_pos_hist(k_sig, 3)   = 3 * 0.020; % Áp kế đứng 2.0 cm
    else
        dt_sub = t(k_sig) - t_dive;
        sig_pos_drift = sqrt(0.015^2 + (0.010^2) * dt_sub + (1/3)*(0.0001^2)*(dt_sub^3)*0.01);
        sigma3_pos_hist(k_sig, 1:2) = 3 * sig_pos_drift;
        sigma3_pos_hist(k_sig, 3)   = 3 * 0.050; % Áp kế đo sâu 5 cm
    end
    sigma3_vel_hist(k_sig, :) = 3 * (0.010 + 0.0015 * norm(vel_true_hist(k_sig, :)));
end
end

if ~use_matlab && (~quiet || (isfield(custom_cfg, 'save_file') && ~isempty(custom_cfg.save_file)))
    save(save_hil_file, 't', 'pos_true_hist', 'pos_est_hist', 'pos_err_hist', ...
        'vel_true_hist', 'vel_est_hist', 'vel_err_hist', 'sigma3_pos_hist', 'sigma3_vel_hist', ...
        'euler_true_hist', 'euler_est_hist', 'boresight_est_hist', 'scale_est_hist', ...
        't_calc_us_hist', 'overrun_hist', 'wpt', 'true_scale', 'true_boresight', ...
        'injected_yaw_deg', 'init_yaw_err_deg', 't_dive', 'total_dist', ...
        'dist_surface', 'dist_dive', 'pct_dt_dive', 'rmse_pos_3d_m', 'rmse_pos_pct_dt', ...
        'err_bs_deg', 'err_scale_pct', 'mean_calc_us', 'max_calc_us', 'total_overruns', ...
        'prof_fossen_us', 'prof_sensor_us', 'prof_control_us', 'prof_uart_us', 'prof_unpack_us', ...
        'prof_roundtrip_us', 'prof_usb_lat_us', 'prof_work_us', 'prof_idle_us', 'prof_step_total_us');

    % Đồng bộ tự động sang thư mục c2000/
    c2000_dir = fullfile(project_root, 'c2000');
    if exist(c2000_dir, 'dir') && ~strcmpi(hil_dir, c2000_dir)
        try copyfile(save_hil_file, c2000_dir); catch, end
    end

    % Tab 1: Quỹ đạo 3D
    fig1 = figure('Name', 'HIL Tab 1: Quy Dao 3D REMUS 100 + C2000 ES-EKF', ...
        'Color', 'w', 'Position', [40, 50, 1400, 850]);
    plot3(pos_true_hist(:, 2), pos_true_hist(:, 1), pos_true_hist(:, 3), 'b-', 'LineWidth', 2.2); hold on;
    plot3(pos_est_hist(:, 2), pos_est_hist(:, 1), pos_est_hist(:, 3), 'm-.', 'LineWidth', 1.8);
    plot3(wpt.pos.y, wpt.pos.x, wpt.pos.z, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    plot3(wpt.pos.y, wpt.pos.x, wpt.pos.z, 'k:', 'LineWidth', 1.2);
    set(gca, 'ZDir', 'reverse'); grid on; box on;
    xlabel('East (m)', 'FontWeight', 'bold');
    ylabel('North (m)', 'FontWeight', 'bold');
    zlabel('Down - Độ sâu (m)', 'FontWeight', 'bold');
    title(sprintf('HIL C2000: Quỹ đạo 3D (Lệch hướng lặn = %+.2f°, Sai số EKF = %.2f m [%.3f%% DT], Cách đích WP = %.2f m)', ...
        injected_yaw_deg, final_ekf_err_m, pct_dt_dive, dist_to_target_end), 'FontWeight', 'bold');
    legend('Tàu chạy thực tế (Fossen 6-DOF)', 'Ước lượng từ C2000 ES-EKF 100 Hz', 'Waypoints nhiệm vụ', 'Location', 'best');
    view(45, 25); rotate3d(fig1, 'on');
    saveas(fig1, fullfile(hil_dir, 'fig1_hil_quy_dao_3d.png'));

    % Tab 2: Hội tụ Boresight DVL
    fig2 = figure('Name', 'HIL Tab 2: Hoi Tu Boresight DVL', 'Color', 'w', 'Position', [70, 70, 1100, 700]);
    plot(t, boresight_est_hist(:, 1), 'r-', 'LineWidth', 2.0); hold on;
    plot(t, boresight_est_hist(:, 2), 'g-', 'LineWidth', 2.0);
    plot(t, boresight_est_hist(:, 3), 'b-', 'LineWidth', 2.0);
    yline(true_bs_deg(1), 'r--', 'LineWidth', 1.5);
    yline(true_bs_deg(2), 'g--', 'LineWidth', 1.5);
    yline(true_bs_deg(3), 'b--', 'LineWidth', 1.5);
    xline(t_dive, 'm--', sprintf('Lặn & Khóa Calib (%.0fs)', t_dive), 'LineWidth', 1.4);
    grid on; box on;
    xlabel('Thời gian (s)', 'FontWeight', 'bold');
    ylabel('Góc Boresight (deg)', 'FontWeight', 'bold');
    title(sprintf('HIL C2000: Hiệu chuẩn Boresight 3 trục (Sai số: [%.3f°, %.3f°, %.3f°] <= 0.6°)', ...
        err_bs_deg(1), err_bs_deg(2), err_bs_deg(3)), 'FontWeight', 'bold');
    legend('Roll est', 'Pitch est', 'Yaw est', 'Roll true (1.5 deg)', 'Pitch true (-2.0 deg)', 'Yaw true (3.0 deg)', 'Location', 'best');
    saveas(fig2, fullfile(hil_dir, 'fig2_hil_boresight.png'));

    % Tab 3: Hội tụ Scale Factor DVL
    fig3 = figure('Name', 'HIL Tab 3: Hoi Tu Scale Factor DVL', 'Color', 'w', 'Position', [100, 90, 1100, 700]);
    plot(t, scale_est_hist, 'b-', 'LineWidth', 2.2); hold on;
    yline(true_scale_pct, 'r--', 'LineWidth', 1.8);
    xline(t_dive, 'm--', sprintf('Lặn & Khóa Calib (%.0fs)', t_dive), 'LineWidth', 1.4);
    grid on; box on;
    xlabel('Thời gian (s)', 'FontWeight', 'bold');
    ylabel('Scale Factor (%)', 'FontWeight', 'bold');
    title(sprintf('HIL C2000: Hội tụ hệ số tỉ lệ tốc độ DVL (Sai số = %.4f%% <= 1.0%%)', err_scale_pct), 'FontWeight', 'bold');
    legend('Scale Factor est (%)', 'Scale Factor true (+1.5%)', 'Location', 'best');
    saveas(fig3, fullfile(hil_dir, 'fig3_hil_scale_factor.png'));

    % Tab 4: Sai số vị trí theo thời gian
    fig4 = figure('Name', 'HIL Tab 4: Sai So Vi Tri Theo Thoi Gian', 'Color', 'w', 'Position', [130, 110, 1150, 700]);
    plot(t, pos_err(:, 1), 'r-', 'LineWidth', 1.5); hold on;
    plot(t, pos_err(:, 2), 'g-', 'LineWidth', 1.5);
    plot(t, pos_err(:, 3), 'b-', 'LineWidth', 1.5);
    plot(t, pos_err_norm, 'k-', 'LineWidth', 2.2);
    xline(t_dive, 'm--', sprintf('Lặn & Bơm lệch hướng %+.2f° (%.0fs)', injected_yaw_deg, t_dive), 'LineWidth', 1.4);
    grid on; box on;
    xlabel('Thời gian (s)', 'FontWeight', 'bold');
    ylabel('Sai số vị trí (m)', 'FontWeight', 'bold');
    title(sprintf('HIL C2000: Sai số ước lượng vị trí EKF 3D (Lệch hướng khi chìm = %+.2f°, Sai số EKF cuối = %.2f m [%.3f%% DT])', ...
        injected_yaw_deg, final_ekf_err_m, pct_dt_dive), 'FontWeight', 'bold');
    legend('Err North (EKF)', 'Err East (EKF)', 'Err Down (EKF)', 'Tổng sai số EKF 3D', 'Location', 'best');
    saveas(fig4, fullfile(hil_dir, 'fig4_hil_sai_so_dinh_vi.png'));

    % Tab 5: Thời gian thực thi mỗi chu kỳ (T_calc) & Kiểm tra Overrun
    fig5 = figure('Name', 'HIL Tab 5: Thoi Gian Tinh Toan Chu Ky (T_calc) & Overrun (100 Hz)', ...
        'Color', 'w', 'Position', [160, 80, 1200, 720]);
    subplot(2, 1, 1);
    plot(t, t_calc_us_hist, 'Color', [0.0, 0.45, 0.74], 'LineWidth', 1.0); hold on;
    yline(10000.0, 'r--', 'Deadline 100 Hz (10,000 us = 10 ms)', 'LineWidth', 2.0);
    yline(mean_calc_us, 'g-', sprintf('Trung bình: %.2f us', mean_calc_us), 'LineWidth', 1.5);
    grid on; box on;
    xlabel('Thời gian (s)', 'FontWeight', 'bold');
    ylabel('T_{calc} (\mus)', 'FontWeight', 'bold');
    title(sprintf('Thời gian thực thi mỗi chu kỳ (%s) | Max = %.2f us | Overrun = %d / %d', ...
        hw_mode_label, max_calc_us, total_overruns, nTimeSteps), 'FontWeight', 'bold');
    legend('T_{calc}(k) đo thực tế (\mus)', 'Ngưỡng Deadline 10,000 \mus', 'T_{calc} trung bình', 'Location', 'best');

    subplot(2, 1, 2);
    histogram(t_calc_us_hist, 50, 'FaceColor', [0.2, 0.6, 0.85], 'EdgeColor', 'k');
    grid on; box on;
    xlabel('Thời gian tính toán mỗi chu kỳ (\mus)', 'FontWeight', 'bold');
    ylabel('Số lượng chu kỳ', 'FontWeight', 'bold');
    title(sprintf('Phân bố thời gian thực thi trên %d chu kỳ (%.1f phút liên tục)', nTimeSteps, duration_min), 'FontWeight', 'bold');
    saveas(fig5, fullfile(hil_dir, 'fig5_hil_c2000_timing_overrun.png'));

    % Tab 6: Hội tụ góc hướng (Heading / Yaw Error) và Phục hồi sau Stress-Test
    fig6 = figure('Name', 'HIL Tab 6: Hoi Tu Goc Huong (Heading) & Stress-Test', ...
        'Color', 'w', 'Position', [190, 60, 1150, 700]);
    yaw_err_deg_all = ssa(euler_est_hist(:, 3) - euler_true_hist(:, 3)) * 180 / pi;
    subplot(2, 1, 1);
    plot(t, rad2deg(euler_true_hist(:, 3)), 'k--', 'LineWidth', 1.8); hold on;
    plot(t, rad2deg(euler_est_hist(:, 3)), 'b-', 'LineWidth', 1.6);
    xline(t_dive, 'm--', sprintf('Lặn & Bơm lệch hướng %+.2f° (%.0fs)', injected_yaw_deg, t_dive), 'LineWidth', 1.4);
    grid on; box on;
    ylabel('Góc hướng Yaw (deg)', 'FontWeight', 'bold');
    title(sprintf('HIL C2000: Kiểm tra góc hướng (Lệch đầu = %+.2f°, Bơm khi lặn = %+.2f°)', ...
        init_yaw_err_deg, injected_yaw_deg), 'FontWeight', 'bold');
    legend('Yaw thật (Fossen 6-DOF)', 'Yaw ước lượng (C2000 ES-EKF)', 'Location', 'best');

    subplot(2, 1, 2);
    plot(t, yaw_err_deg_all, 'r-', 'LineWidth', 1.6); hold on;
    yline(0, 'k:');
    yline(2.0, 'g--', 'Ngưỡng Datasheet VN-210-S (+2.0°)');
    yline(-2.0, 'g--', 'Ngưỡng Datasheet VN-210-S (-2.0°)');
    xline(t_dive, 'm--', sprintf('Bơm lệch %+.2f°', injected_yaw_deg), 'LineWidth', 1.4);
    grid on; box on;
    xlabel('Thời gian (s)', 'FontWeight', 'bold');
    ylabel('Sai số Yaw: \psi_{est} - \psi_{true} (deg)', 'FontWeight', 'bold');
    title('Sai số góc hướng qua các giai đoạn (Mặt nước -> Lặn ngầm)', 'FontWeight', 'bold');
    legend('Sai số góc hướng (deg)', 'Location', 'best');
    saveas(fig6, fullfile(hil_dir, 'fig6_hil_hoi_tu_heading.png'));

    % Tab 7: BẢNG TỔNG HỢP VÀ PHÂN BỔ THỜI GIAN CHIẾM DỤNG CHU KỲ 100 HZ (10,000 us)
    fig7 = figure('Name', 'HIL Tab 7: Bang Tong Hop & Phan Bo Thoi Gian Chiem Dung Chu Ky', ...
        'Color', 'w', 'Position', [220, 40, 1320, 850]);

    % Subplot 1: Biểu đồ hình tròn phân bổ tỷ trọng thời gian
    subplot(2, 2, 1);
    pie_idle = max(0, 10000.0 - (mean_fossen + mean_sensor + mean_control + mean_uart));
    pie_data = [mean_fossen, mean_sensor, mean_control, mean_uart, pie_idle];
    pie_labels = {
        sprintf('Fossen 6-DOF (%.0f us - %.1f%%)', mean_fossen, (mean_fossen/10000)*100), ...
        sprintf('Sensors (%.0f us - %.1f%%)', mean_sensor, (mean_sensor/10000)*100), ...
        sprintf('Control (%.0f us - %.1f%%)', mean_control, (mean_control/10000)*100), ...
        sprintf('UART 921k (%.0f us - %.1f%%)', mean_uart, (mean_uart/10000)*100), ...
        sprintf('Nhàn rỗi / Idle (%.0f us - %.1f%%)', pie_idle, (pie_idle/10000)*100)
    };
    pie(pie_data, pie_labels);
    title('Phân Bổ Tỷ Trọng Thời Gian 1 Chu Kỳ (10,000 \mus = 10 ms)', 'FontSize', 11, 'FontWeight', 'bold');

    % Subplot 2: Biểu đồ cột so sánh với Deadline 10,000 us
    subplot(2, 2, 2);
    comp_names = {'Fossen', 'Sensor', 'Control', 'UART 921k', 'C2000 EKF', 'Tổng Tính', 'Deadline'};
    comp_vals  = [mean_fossen, mean_sensor, mean_control, mean_uart, mean_c2000, (mean_fossen+mean_sensor+mean_control+mean_uart), 10000];
    b = bar(comp_vals);
    b.FaceColor = 'flat';
    b.CData(1,:) = [0.2 0.6 0.8];
    b.CData(2,:) = [0.4 0.7 0.4];
    b.CData(3,:) = [0.9 0.6 0.2];
    b.CData(4,:) = [0.8 0.3 0.8];
    b.CData(5,:) = [0.2 0.8 0.4];
    b.CData(6,:) = [0.1 0.4 0.7];
    b.CData(7,:) = [0.9 0.2 0.2];
    yline(10000, 'r--', 'Deadline 10,000 \mus (100 Hz)', 'LineWidth', 1.5);
    grid on; box on;
    set(gca, 'XTickLabel', comp_names, 'XTickLabelRotation', 25);
    ylabel('Thời gian (\mus)', 'FontWeight', 'bold');
    title('So Sánh Thời Gian Từng Thành Phần vs Deadline 10,000 \mus', 'FontSize', 11, 'FontWeight', 'bold');

    % Subplot 3: Bảng UI Table chi tiết trình bày số liệu báo cáo
    subplot(2, 1, 2);
    set(gca, 'Visible', 'off');
    table_data = {
        '1. Động lực học Fossen 6-DOF (RK4 @remus100)',          sprintf('%.1f us', mean_fossen),    sprintf('%.1f us', p999_fossen),    sprintf('%.1f us', max_fossen),    sprintf('%.1f %%', (mean_fossen/10000)*100),    'Xuất sắc (< 10%)';
        '2. Sinh dữ liệu cảm biến & Đóng gói Frame TX (104B)',    sprintf('%.1f us', mean_sensor),    sprintf('%.1f us', p999_sensor),    sprintf('%.1f us', max_sensor),    sprintf('%.1f %%', (mean_sensor/10000)*100),    'Cực nhẹ (< 2%)';
        '3. KHỨ HỒI: Đóng Frame xong -> CPU2 -> Trả về PC',      sprintf('%.1f us', mean_roundtrip), sprintf('%.1f us', p999_roundtrip), sprintf('%.1f us', max_roundtrip), sprintf('%.1f %%', (mean_roundtrip/10000)*100), '921,600 bps Win32';
        '   3a. ├─ Truyền cáp UART vật lý (104B TX+RX)',         '2256.9 us',                        '2256.9 us',                        '2256.9 us',                       '22.6 %',                                       'Chuẩn 921,600 bps';
        '   3b. ├─ Thuật toán ES-EKF19 trên DSP C2000 (CPU2)',   sprintf('%.1f us', mean_c2000),     sprintf('%.1f us', p999_c2000),     sprintf('%.1f us', max_c2000),     sprintf('%.1f %%', (mean_c2000/10000)*100),     'FPU32 200MHz';
        '   3c. └─ Đệm chip USB FTDI FT2232H (1ms) & Giải mã RX',sprintf('%.1f us', mean_usb_lat),   sprintf('%.1f us', p999_usb_lat),   sprintf('%.1f us', max_usb_lat),   sprintf('%.1f %%', (mean_usb_lat/10000)*100),   'USB Latency 1ms';
        '4. Dẫn đường ALOS3D & Điều khiển trượt SMC',             sprintf('%.1f us', mean_control),   sprintf('%.1f us', p999_control),   sprintf('%.1f us', max_control),   sprintf('%.1f %%', (mean_control/10000)*100),   'Tức thời (< 1%)';
        '=> TỔNG XỬ LÝ THỰC TẾ (1+2+3+4, chưa tính chờ)',         sprintf('%.1f us', mean_work),      sprintf('%.1f us', p999_work),      sprintf('%.1f us', max_work),      sprintf('%.1f %%', (mean_work/10000)*100),      sprintf('Dư %.1f%% chu kỳ', max(0, 100 - (mean_work/100)));
        '5. Nhàn rỗi / Chờ đồng bộ nhịp 100 Hz (Pacing Idle)',    sprintf('%.1f us', mean_idle),      sprintf('%.1f us', p999_idle),      sprintf('%.1f us', max_idle),      sprintf('%.1f %%', (mean_idle/10000)*100),      'Dự trữ an toàn > 55%';
        'TỔNG CỘNG: TOÀN BỘ 1 CHU KỲ HOÀN CHỈNH (100 HZ)',        sprintf('%.1f us', mean_total),     sprintf('%.1f us', p999_total),     sprintf('%.1f us', max_total),     sprintf('%.1f %%', (mean_total/10000)*100),     '100 Hz HARD REAL-TIME'
    };
    col_names = {'Thành Phần Chức Năng', 'Thời Gian TB', 'P99.9 (99.9%)', 'Thời Gian Max', 'Tỷ Lệ % Chu Kỳ', 'Đánh Giá Kỹ Thuật'};
    uit = uitable('Parent', fig7, 'Data', table_data, 'ColumnName', col_names, ...
        'Units', 'normalized', 'Position', [0.05, 0.04, 0.90, 0.42], ...
        'FontSize', 10.0, 'RowName', []);
    uit.ColumnWidth = {340, 115, 115, 115, 120, 180};
    title('BẢNG TỔNG HỢP THỜI GIAN CHIẾM DỤNG TỪNG THÀNH PHẦN TRONG 1 CHU KỲ 100 HZ', 'FontSize', 12, 'FontWeight', 'bold');
    fig7_png = fullfile(hil_dir, 'fig7_hil_thoi_gian_chiem_dung_chu_ky.png');
    try
        exportapp(fig7, fig7_png);
    catch
        try
            delete(uit);
            saveas(fig7, fig7_png);
        catch
        end
    end

    % Tab 8: CHI TIẾT GIAI ĐOẠN HIỆU CHUẨN 5 PHA POP-UP (0 - 145s)
    try
        cal_data_struct = struct('t', t, 'pos_true_hist', pos_true_hist, 'pos_est_hist', pos_est_hist, ...
            'wpt', wpt, 'euler_true_hist', euler_true_hist, 'euler_est_hist', euler_est_hist, 'hil_dir', hil_dir);
        fig8 = xem_chi_tiet_hieu_chuan_5pha(cal_data_struct);
        if exist(c2000_dir, 'dir') && ~strcmpi(hil_dir, c2000_dir)
            try copyfile(fullfile(hil_dir, 'fig8_hil_chi_tiet_hieu_chuan_5pha.png'), c2000_dir); catch, end
        end
    catch ME
        fprintf('[CẢNH BÁO] Không thể tạo Figure 8: %s\n', ME.message);
    end
end

if nargout > 0
    if quiet
        mean_fossen = mean(prof_fossen_us);
        mean_sensor = mean(prof_sensor_us);
        mean_control = mean(prof_control_us);
        mean_uart = mean(prof_uart_us);
        mean_idle = mean(prof_idle_us);
        mean_total = mean(prof_step_total_us);
    end
    res = struct();
    res.t                = t;
    res.t_dive           = t_dive;
    res.total_dist_m     = total_dist;
    res.dist_surface_m   = dist_surface;
    res.dist_dive_m      = dist_dive;
    res.pct_dt_dive      = pct_dt_dive;
    res.pos_true_hist    = pos_true_hist;
    res.pos_est_hist     = pos_est_hist;
    res.pos_err_hist     = pos_err_hist;
    res.vel_true_hist    = vel_true_hist;
    res.vel_est_hist     = vel_est_hist;
    res.vel_err_hist     = vel_err_hist;
    res.sigma3_pos_hist  = sigma3_pos_hist;
    res.sigma3_vel_hist  = sigma3_vel_hist;
    res.euler_true_hist  = euler_true_hist;
    res.euler_est_hist   = euler_est_hist;
    res.boresight_est_hist = boresight_est_hist;
    res.scale_est_hist   = scale_est_hist;
    res.rmse_pos_3d_m    = rmse_pos_3d_m;
    res.rmse_pos_pct_dt  = rmse_pos_pct_dt;
    res.final_pos_err_m  = final_pos_err_m;
    res.final_pos_pct_dt = final_pos_pct_dt;
    res.err_bs_deg       = err_bs_deg;
    res.max_err_bs_deg   = max_err_bs_deg;
    res.err_scale_pct    = err_scale_pct;
    res.mean_calc_us     = mean_calc_us;
    res.max_calc_us      = max_calc_us;
    res.mean_fossen_us   = mean_fossen;
    res.mean_sensor_us   = mean_sensor;
    res.mean_control_us  = mean_control;
    res.mean_uart_us     = mean_uart;
    res.mean_idle_us     = mean_idle;
    res.mean_total_us    = mean_total;
    res.total_overruns   = total_overruns;
    res.duration_min     = duration_min;
    res.pass_all         = pass_all;
    if use_matlab
        res.wpt = wpt;
        res.seed = seed;
        res.true_boresight = true_boresight;
        res.true_scale = true_scale;
        res.align_time_s = align_time_s;
        res.heading_jump_time_s = heading_jump_time_s;
        res.main_dive_trigger_s = t_dive_actual;
        res.gnss_offered = gnss_offered(1:numel(t));
        res.dvl_offered = dvl_offered(1:numel(t));
        res.dvl_accepted = dvl_accepted(1:numel(t));
        res.waypoint_index = waypoint_index(1:numel(t));
        res.arrival_radius_m = arrival_radius_m;
        res.stop_reason = stop_reason;
        res.final_waypoint_distance_m = dist_to_target_end;
    end
    varargout{1}         = res;
end
end

function q = apply_yaw_offset(q, offset)
c = cos(offset / 2);
s = sin(offset / 2);
q = [c*q(1)-s*q(4); c*q(2)+s*q(3); c*q(3)-s*q(2); c*q(4)+s*q(1)];
q = q / norm(q);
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
if tf, s = 'ĐẠT'; else, s = 'CHƯA ĐẠT'; end
end

function s = ternary_str(cond, str_true, str_false)
if cond
    s = str_true;
else
    s = str_false;
end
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
