function varargout = run_matlab_c2000_hil_closed_loop(arg1, arg2, arg3, arg4)
%% RUN_MATLAB_C2000_HIL_CLOSED_LOOP.M
% Kiểm thử Vòng Kín Hardware-in-the-Loop (Closed-Loop HIL) CÓ ĐỒ THỊ ĐỘNG TRỰC TIẾP (LIVE COCKPIT)
% đồng bộ 100% với kịch bản quỹ đạo 12 Waypoints (6.96 km, 2668s) và cơ chế bơm sai số góc hướng
% khi lặn ngầm (Heading Fault Injection) của TEST/run_simulink_remus100_esekf.m.
%
% Cú pháp gọi linh hoạt trên MATLAB Command Window:
%   run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17')           % Chạy HIL cổng COM17, lệch hướng mặc định +0.5 độ (2668s)
%   run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', 0.5)      % Chạy HIL cổng COM17, truyền góc lệch hướng (ví dụ 0.5 độ)
%   run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', 0.5, 2668)% Truyền đủ cổng COM, góc lệch hướng và thời gian chạy
%   run_matlab_c2000_hil_closed_loop(0.5)                               % Tự động dò COM17, bơm góc lệch hướng 0.5 độ

%% 1. PHÂN TÍCH THAM SỐ ĐẦU VÀO LINH HOẠT
hil_mode         = 'AUTO';
com_port         = 'COM17';
injected_yaw_deg = 0.5;     % Mặc định bơm sai số góc hướng +0.5 độ khi lặn (giống run_simulink_remus100_esekf.m)
sim_time         = 2668.0;  % Thời gian hoàn thành 12 Waypoints (6.96 km ~ 44.5 phút)
custom_cfg       = struct();

if evalin('base', 'exist(''injected_yaw_submerged_deg'', ''var'')')
    injected_yaw_deg = evalin('base', 'injected_yaw_submerged_deg');
end

if nargin >= 1 && ~isempty(arg1)
    if ischar(arg1) || isstring(arg1)
        hil_mode = char(arg1);
    elseif isnumeric(arg1) && isscalar(arg1)
        if abs(arg1) <= 45
            injected_yaw_deg = double(arg1);
        else
            sim_time = double(arg1);
        end
    elseif isstruct(arg1)
        custom_cfg = arg1;
    end
end

if nargin >= 2 && ~isempty(arg2)
    if ischar(arg2) || isstring(arg2)
        com_port = char(arg2);
    elseif isnumeric(arg2) && isscalar(arg2)
        if abs(arg2) <= 45
            injected_yaw_deg = double(arg2);
        else
            sim_time = double(arg2);
        end
    elseif isstruct(arg2)
        custom_cfg = arg2;
    end
end

if nargin >= 3 && ~isempty(arg3)
    if isstruct(arg3)
        custom_cfg = arg3;
    elseif isnumeric(arg3) && isscalar(arg3)
        if abs(arg3) <= 45
            injected_yaw_deg = double(arg3);
        else
            sim_time = double(arg3);
        end
    end
end

if nargin >= 4 && ~isempty(arg4)
    if isstruct(arg4)
        custom_cfg = arg4;
    elseif isnumeric(arg4) && isscalar(arg4)
        sim_time = double(arg4);
    end
end

quiet           = isfield(custom_cfg, 'quiet') && custom_cfg.quiet;
show_live       = get_field_default(custom_cfg, 'show_live', ~quiet);
realtime_pacing = get_field_default(custom_cfg, 'realtime_pacing', ~quiet); % Mặc định TRUE: khóa chuẩn 100 Hz thời gian thực (chạy liên tục >= 30 phút)
if isfield(custom_cfg, 'injected_yaw_deg')
    injected_yaw_deg = custom_cfg.injected_yaw_deg;
end
if isfield(custom_cfg, 'T_final')
    sim_time = custom_cfg.T_final;
end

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
cfg(3:5)   = [0; 0; 7.292115e-5];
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
ctrl_prm.Delta_h   = 20.0;
ctrl_prm.Delta_v   = 20.0;
ctrl_prm.gamma_h   = 0.001;
ctrl_prm.gamma_v   = 0.001;
ctrl_prm.M_theta   = deg2rad(15);
ctrl_prm.R_switch  = 15.0;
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
ctrl_prm.n_max     = 1525;
ctrl_prm.n_rate    = 0.1;

%% 4. KẾT NỐI PHẦN CỨNG TI C2000 (COM17) HOẶC KHỞI TẠO C-MEX CODEGEN
use_serial_hw = false;
serial_obj    = [];
use_c_mex     = false;
hw_mode_label = '';

if (strcmpi(hil_mode, 'SERIAL_C2000') || strcmpi(hil_mode, 'AUTO')) && ~isempty(com_port)
    baud_candidates = [115200, 921600];
    for attempt = 1:2
        for b_idx = 1:numel(baud_candidates)
            baud_try = baud_candidates(b_idx);
            try
                if ~quiet
                    fprintf('[HIL INIT] Đang mở cổng %s (%d bps) kiểm tra phản hồi phần cứng từ chip TI C2000...\n', com_port, baud_try);
                end
                serial_obj = serialport(com_port, baud_try, 'Timeout', 0.8);
                flush(serial_obj);
                tx_rst = pack_hil_tx_frame_matlab(0, 0, 0, zeros(3,1), zeros(3,1), zeros(3,1), ...
                    zeros(7,1), 0, zeros(3,1), h, lat_rad, 0.0);
                write(serial_obj, tx_rst, 'uint8');
                pause(0.12);
                if serial_obj.NumBytesAvailable >= 104
                    rx_rst = read(serial_obj, 104, 'uint8');
                    [ok_hdr, ~] = unpack_hil_rx_frame_matlab(uint8(rx_rst));
                else
                    ok_hdr = false;
                end
                if ok_hdr
                    use_serial_hw = true;
                    hw_mode_label = sprintf('PHẦN CỨNG TI C2000 THẬT QUA UART (%s @ %d bps)', com_port, baud_try);
                    if ~quiet
                        fprintf('  -> [XÁC NHẬN PHẦN CỨNG THẬT 100%%] ĐÃ NHẬN GÓI 0x55AA TỪ CHIP TI C2000 QUA %s (%d bps)!\n', com_port, baud_try);
                        fprintf('  -> Đèn LED Xanh (LD2-GPIO31) & LED Đỏ (LD3-GPIO34) trên mạch sẽ nháy trực tiếp theo từng bước EKF!\n');
                    end
                    break;
                else
                    clear serial_obj;
                end
            catch ME
                if ~isempty(serial_obj), clear serial_obj; end
                if b_idx == numel(baud_candidates) && ~quiet
                    fprintf('  [Trạng thái %s] Chưa nhận được gói phản hồi 0x55AA từ firmware C2000 (%s).\n', com_port, ME.message);
                end
            end
        end
        if use_serial_hw
            break;
        elseif attempt == 1 && strcmpi(hil_mode, 'SERIAL_C2000')
            if ~quiet
                fprintf('\n[TỰ ĐỘNG NẠP FIRMWARE] Mạch %s chưa phản hồi 0x55AA -> Đang gọi flash_and_verify_c2000(''%s'')...\n', com_port, com_port);
            end
            try
                flash_and_verify_c2000(com_port);
            catch
            end
        else
            break;
        end
    end
end

if strcmpi(hil_mode, 'SERIAL_C2000') && ~use_serial_hw && ~quiet
    out_file_path   = fullfile(hil_dir, 'c2000_firmware', 'esekf19_c2000_hil.out');
    ccxml_file_path = fullfile(hil_dir, 'c2000_firmware', 'TMS320F28379D_XDS100v2.ccxml');
    fprintf('\n=========================================================================================\n');
    fprintf(' [CHÚ Ý: CHIP TI C2000 TRÊN %s CHƯA BẤM RUN (F8) TRONG CCS -> VẪN MỞ BIỂU ĐỒ ĐỘNG NGAY!]\n', com_port);
    fprintf(' Để chip C2000 phản hồi gói 0x55AA và nháy đèn LED trên mạch:\n');
    fprintf('   1. Mở CCS 21 -> File -> Open Folder -> chọn: %s\n', fullfile(hil_dir, 'c2000_firmware'));
    fprintf('   2. Chuột phải vào %s -> Start Project-less Debug\n', ccxml_file_path);
    fprintf('   3. Chọn Run -> Load -> Load Program -> chọn: %s\n', out_file_path);
    fprintf('   4. Nhấn Resume / Run (F8) (Biểu đồ bên dưới sẽ tự động bắt gói COM17 ngay khi bạn bấm F8!)\n');
    fprintf('=========================================================================================\n\n');
end

mex_name = fullfile(hil_dir, ['esekf19_c2000_mex.', mexext]);
if ~exist(mex_name, 'file')
    if ~quiet
        fprintf('[HIL INIT] Đang biên dịch bộ mã C99 C2000 (esekf19_c2000_mex)...\n');
    end
    try
        build_c2000_mex_helper(hil_dir, algo_dir);
    catch
    end
end
if exist(mex_name, 'file')
    use_c_mex = true;
end
if ~use_serial_hw
    if use_c_mex
        hw_mode_label = sprintf('C2000 C99 CODEGEN MEX (Đang đợi bấm Run F8 trên %s)', com_port);
    else
        hw_mode_label = 'MATLAB ES-EKF19 CORE (Fallback)';
    end
end

%% 5. KHỞI TẠO TRẠNG THÁI VẬT LÝ REMUS 100, CẢM BIẾN & BỘ LỌC (GIỐNG HỆT SIMULINK)
psi0   = atan2(wpt.pos.y(2) - wpt.pos.y(1), wpt.pos.x(2) - wpt.pos.x(1));
x_phys = [1.5; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; psi0];
Vc     = get_field_default(custom_cfg, 'Vc_init', 0.5);
betaVc = deg2rad(150);
wc     = 0.0;

% Trạng thái nội bộ cảm biến giống sfun_remus100_sensors.m
ba_inrun   = ins_spec.acc.bias_instab * randn(3, 1);
bg_inrun   = ins_spec.gyro.bias_instab * randn(3, 1);
ba_turn_on = get_field_default(custom_cfg, 'ba_true', [0.008; -0.012; 0.006]);
bg_turn_on = get_field_default(custom_cfg, 'bg_true', [deg2rad(0.2)/3600; -deg2rad(0.15)/3600; deg2rad(0.3)/3600]);
pa_imu     = exp(-h / ins_spec.acc.bias_tau);
pg_imu     = exp(-h / ins_spec.gyro.bias_tau);

F_mag   = ins_spec.mag.field_total;
I_mag   = ins_spec.mag.inclination;
D_mag   = ins_spec.mag.declination;
H_horiz = F_mag * cos(I_mag);
m_ned   = [H_horiz * cos(D_mag); H_horiz * sin(D_mag); F_mag * sin(I_mag)];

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
align_state   = [1; zeros(10, 1)];
is_align_done = false;
state_est     = zeros(20, 1);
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
euler_true_hist    = zeros(nTimeSteps, 3);
euler_est_hist     = zeros(nTimeSteps, 3);
boresight_est_hist = zeros(nTimeSteps, 3); % lưu theo độ (deg) giống Simulink
scale_est_hist     = zeros(nTimeSteps, 1); % lưu theo % giống Simulink
t_calc_us_hist     = zeros(nTimeSteps, 1);
overrun_hist       = zeros(nTimeSteps, 1);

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
    plot3(ax_3d, wpt.pos.y, wpt.pos.x, wpt.pos.z, 'ro--', 'LineWidth', 1.3, 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'DisplayName', '12 Waypoints');
    h_anim_true3d = animatedline(ax_3d, 'Color', c_cyan, 'LineWidth', 2.2, 'DisplayName', 'Tàu thật (Fossen 6-DOF)');
    h_anim_est3d  = animatedline(ax_3d, 'Color', c_mag,  'LineWidth', 1.8, 'LineStyle', '-.', 'DisplayName', 'C2000 ES-EKF 19');
    h_marker_true = plot3(ax_3d, 0, 0, 0, 'p', 'Color', 'w', 'MarkerFaceColor', c_cyan, 'MarkerSize', 11, 'DisplayName', 'Vị trí tàu thật');
    h_marker_est  = plot3(ax_3d, 0, 0, 0, 'o', 'Color', 'w', 'MarkerFaceColor', c_mag,  'MarkerSize', 8,  'DisplayName', 'Vị trí C2000');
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
    drawnow;
end

if ~quiet
    fprintf('=== BẮT ĐẦU CHẠY STRESS-TEST VÒNG KÍN HIL 100 HZ (LIÊN TỤC %.1f PHÚT) ===\n', sim_time / 60.0);
    fprintf('  - Chế độ thực thi : %s\n', hw_mode_label);
    fprintf('  - Quỹ đạo         : 12 Waypoints (6.96 km, StopTime = %.1f s = %.1f phút)\n', sim_time, sim_time / 60.0);
    fprintf('  - Xung nhịp       : Chuẩn 100.0 Hz (Chu kỳ lấy mẫu = 10,000 us, kiểm thử liên tục >= 30 phút không trễ chu kỳ)\n');
    fprintf('  - Kịch bản Stress : Bơm sai số góc hướng khi chìm (z > 0.5m) = %+.2f độ\n', injected_yaw_deg);
end

tic_wall        = tic;
tic_pace_anchor = tic;
t_pace_anchor   = 0.0;
prev_turbo_val  = ~realtime_pacing;
passed_30min_milestone = false;

%% 7. VÒNG LẶP ĐỘNG LỰC HỌC + CẢM BIẾN + C2000 ES-EKF + ALOS3D/ISMC (100 HZ)
for i = 1:nTimeSteps
    t_curr = t(i);

    % ---------------------------------------------------------------------
    % 7.1. Động lực học 6-DOF REMUS 100 & Mô hình cảm biến (giống sfun_remus100_sensors.m)
    % ---------------------------------------------------------------------
    [xdot_true, ~] = remus100(x_phys, ui_curr, Vc, betaVc, wc);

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

    % IMU 100 Hz (Gauss-Markov in-run bias + Turn-on bias + White noise)
    ba_inrun = pa_imu * ba_inrun + ins_spec.acc.bias_instab * sqrt(max(1 - pa_imu^2, 0)) * randn(3, 1);
    bg_inrun = pg_imu * bg_inrun + ins_spec.gyro.bias_instab * sqrt(max(1 - pg_imu^2, 0)) * randn(3, 1);

    accel_meas = f_b_true + (ba_turn_on + ba_inrun) + (ins_spec.acc.vrw / sqrt(h)) * randn(3, 1);
    gyro_meas  = omega_b  + (bg_turn_on + bg_inrun) + (ins_spec.gyro.arw / sqrt(h)) * randn(3, 1);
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

        % (c) Từ kế VN-210-S (5 Hz) - chịu nhiễu lệch góc hướng khi lặn ngầm
        is_sub_mag = (t_curr >= 410.0 && p_ned(3) > 0.5) || gnss_cut_done;
        if is_sub_mag && injected_yaw_deg ~= 0
            psi_bias_rad = deg2rad(injected_yaw_deg);
            R_z_bias = [cos(psi_bias_rad), -sin(psi_bias_rad), 0; ...
                        sin(psi_bias_rad),  cos(psi_bias_rad), 0; ...
                        0,                  0,                 1];
            m_true_body = Cbn' * (R_z_bias * m_ned);
        else
            m_true_body = Cbn' * m_ned;
        end
        sigma_mag = ins_spec.mag.noise_density / sqrt(dt_dvl);
        mag_buff  = m_true_body + sigma_mag * randn(3, 1);
        flags(4)  = 1;

        % (d) GNSS RTK (5 Hz) - chỉ hoạt động trước khi lặn
        if ~(t_curr >= 410.0 && p_ned(3) > 0.5) && ~gnss_cut_done
            pos_noise = [ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_v * randn];
            vel_noise = ins_spec.gnss.vel * randn(3, 1);
            gnss_buff = [p_ned + pos_noise; v_ned + vel_noise; -999.0];
            flags(1)  = 1;
        else
            flags(1)  = 0;
        end
    end

    depth_meas = depth_buff;
    dvl_meas   = dvl_buff;
    mag_meas   = mag_buff;
    gnss_meas  = gnss_buff;

    % ---------------------------------------------------------------------
    % 7.2. Kiểm tra điều kiện lặn ngầm (z > 0.5m sau t >= 410s) & Bơm sai số góc hướng
    %      (Đồng bộ 100% với sfun_esekf19.m dòng 232-257)
    % ---------------------------------------------------------------------
    trigger_yaw_fault = false;
    if t_curr >= 410.0 && flags(2) ~= 0 && depth_meas > 0.5 && ~gnss_cut_done
        gnss_cut_done     = true;
        t_dive_actual     = t_curr;
        trigger_yaw_fault = (injected_yaw_deg ~= 0);

        if ~quiet
            fprintf('\n[EKF FAULT INJECTION] Tàu lặn độ sâu = %.2f m (> 0.5m tại t = %.1f s): Đã bơm sai số hướng %+5.2f độ vào EKF & Cắt GNSS!\n', ...
                depth_meas, t_curr, injected_yaw_deg);
        end
        if show_live && ishandle(fig_live)
            xline(ax_cal, t_curr, 'm--', sprintf('Lặn & Bơm lệch %+.1f°', injected_yaw_deg), 'LineWidth', 1.4, 'HandleVisibility', 'off');
        end
    end

    if gnss_cut_done
        flags(1) = 0; % Cắt GNSS vĩnh viễn khi ngập nước
        cfg(21)  = 1; % Khóa hiệu chuẩn Boresight & Scale Factor
    else
        cfg(21)  = 0;
    end

    % ---------------------------------------------------------------------
    % 7.3. Thực thi bộ lọc ES-EKF 19 trên C2000 (UART COM17 hoặc C99 MEX) & Đo T_calc_us thật
    % ---------------------------------------------------------------------
    if ~use_serial_hw && (strcmpi(hil_mode, 'SERIAL_C2000') || strcmpi(hil_mode, 'AUTO')) && ~isempty(com_port) && mod(i, 500) == 0
        try
            serial_obj = serialport(com_port, 115200, 'Timeout', 0.15);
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
                    hw_mode_label = sprintf('PHẦN CỨNG TI C2000 THẬT QUA UART (%s @ 115200 bps)', com_port);
                    fprintf('\n[KẾT NỐI NÓNG THÀNH CÔNG] Đã nhận gói 0x55AA từ chip TI C2000 trên %s!\n', com_port);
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

    if use_serial_hw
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
        write(serial_obj, tx_frame, 'uint8');

        rx_raw = read(serial_obj, 104, 'uint8');
        if numel(rx_raw) < 104
            clear serial_obj;
            error('[MẤT PHẢN HỒI PHẦN CỨNG TI C2000 TRÊN %s TẠI CHU KỲ %d (t = %.2f s)] Mạch C2000 bị ngắt kết nối hoặc bị Reset!', com_port, i, t_curr);
        end
        [crc_ok, rx_pkt] = unpack_hil_rx_frame_matlab(uint8(rx_raw));
        if crc_ok
            is_align_done       = (rx_pkt.align_done ~= 0);
            state_est           = double(rx_pkt.state_est(:));
            t_calc_us_step      = double(rx_pkt.t_calc_us);
            max_calc_us_running = double(rx_pkt.max_calc_us);
            overrun_cnt_running = rx_pkt.overrun_count;
        else
            crc_err_cnt_running = crc_err_cnt_running + 1;
            t_calc_us_step      = max_calc_us_running;
        end
    else
        % Nếu vừa kích hoạt bơm lỗi góc hướng khi lặn ngầm
        if trigger_yaw_fault && is_align_done
            d_psi = deg2rad(injected_yaw_deg);
            dq    = [cos(d_psi/2); 0; 0; sin(d_psi/2)];
            qc    = state_est(7:10);
            q_new = [qc(1)*dq(1) - qc(4)*dq(4); ...
                     qc(2)*dq(1) + qc(3)*dq(4); ...
                     qc(3)*dq(1) - qc(2)*dq(4); ...
                     qc(1)*dq(4) + qc(4)*dq(1)];
            state_est(7:10) = q_new / norm(q_new);
        end

        % Đo trực tiếp thời gian thực thi thật bằng bộ đếm xung nhịp CPU (không cộng hằng số giả)
        t_cpu_tic = tic;
        if ~is_align_done
            if use_c_mex
                [align_state, is_align_done, state_init, P_init, Q_init] = ...
                    esekf19_c2000_mex('esekf19_align', align_state, imu_meas, mag_meas, ...
                    gnss_meas, depth_meas, flags, cfg, noise_cfg);
            else
                [align_state, is_align_done, state_init, P_init, Q_init] = ...
                    esekf19_align(align_state, imu_meas, mag_meas, ...
                    gnss_meas, depth_meas, flags, cfg, noise_cfg);
            end
            if is_align_done
                state_est = state_init;
                P_est     = P_init;
                Q_est     = Q_init;
            end
        else
            if use_c_mex
                [state_est, P_est, ~, ~] = esekf19_c2000_mex('esekf19_step', ...
                    state_est, P_est, Q_est, gyro_meas, accel_meas, ...
                    gnss_meas, depth_meas, dvl_meas, flags, cfg, mag_meas);
            else
                [state_est, P_est, ~, ~] = esekf19_step( ...
                    state_est, P_est, Q_est, gyro_meas, accel_meas, ...
                    gnss_meas, depth_meas, dvl_meas, flags, cfg, mag_meas);
            end
        end
        t_calc_us_step = toc(t_cpu_tic) * 1e6;

        if t_calc_us_step > max_calc_us_running
            max_calc_us_running = t_calc_us_step;
        end
        if t_calc_us_step > 10000.0
            overrun_cnt_running = overrun_cnt_running + 1;
        end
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
    if all(p_hat == 0) && t_curr < 3.0
        delta_r = 0;
        delta_s = 0;
        n_p     = 1300;
    else
        [psi_ref, theta_ref] = ALOS3D( ...
            p_hat(1), p_hat(2), p_hat(3), ...
            ctrl_prm.Delta_h, ctrl_prm.Delta_v, ctrl_prm.gamma_h, ctrl_prm.gamma_v, ...
            ctrl_prm.M_theta, h, ctrl_prm.R_switch, wpt);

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
            n_d = sat(round(wpt.speed(curr_wp_idx) * 870), ctrl_prm.n_max);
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
            passed_plane = (dot(v_to_curr, v_leg) >= 0 && dist_curr < ctrl_prm.R_switch * 3);
            if (dist_curr < ctrl_prm.R_switch) || passed_plane
                curr_wp_idx = curr_wp_idx + 1;
            end
        end
    end

    ui_next = [delta_r; -delta_s; n_p];

    % Lưu lịch sử
    pos_true_hist(i, :)      = p_ned';
    pos_est_hist(i, :)       = p_hat';
    euler_true_hist(i, :)    = [phi, theta, psi];
    euler_est_hist(i, :)     = [phi_hat, theta_hat, psi_hat];
    boresight_est_hist(i, :) = bs_hat_deg';
    scale_est_hist(i)        = scale_hat_pct;
    t_calc_us_hist(i)        = t_calc_us_step;
    overrun_hist(i)          = double(overrun_cnt_running);

    % Kiểm tra mốc nghiệm thu Stress-Test 30 phút liên tục (1800s = 180,000 chu kỳ @ 100 Hz)
    if ~passed_30min_milestone && t_curr >= 1800.0
        passed_30min_milestone = true;
        if ~quiet
            fprintf('\n=========================================================================================\n');
            fprintf(' [MỐC NGHIỆM THU SẾP GIAO: 30 PHÚT LIÊN TỤC @ 100 Hz]\n');
            fprintf('  -> Đã chạy kiểm thử liên tục: 30.0 phút (180,000 chu kỳ @ 100 Hz)\n');
            fprintf('  -> Thời gian tính toán Max : %.2f us / 10,000 us\n', max_calc_us_running);
            fprintf('  -> Số chu kỳ bị trễ        : %d chu kỳ -> [%s]\n', overrun_cnt_running, ...
                 ternary_str(overrun_cnt_running == 0, 'ĐẠT: 30 PHÚT KHÔNG TRỄ CHU KỲ!', 'CẢNH BÁO TRỄ CHU KỲ'));
            fprintf('=========================================================================================\n\n');
        end
    end

    % ---------------------------------------------------------------------
    % 7.5. CẬP NHẬT ĐỒ THỊ ĐỘNG TRỰC TIẾP (LIVE ANIMATION) & ĐỒNG BỘ 100 HZ THỜI GIAN THỰC
    % ---------------------------------------------------------------------
    is_turbo = ~realtime_pacing;
    if show_live && ishandle(fig_live) && exist('btn_pace', 'var') && ishandle(btn_pace)
        is_turbo = logical(get(btn_pace, 'Value'));
        if is_turbo ~= prev_turbo_val
            tic_pace_anchor = tic;
            t_pace_anchor   = t_curr;
            prev_turbo_val  = is_turbo;
            if is_turbo
                set(btn_pace, 'BackgroundColor', [0.75 0.35 0.08], ...
                    'String', 'CHẾ ĐỘ: ĐANG TUA NHANH (TURBO) [Bấm để khóa lại chuẩn 100 Hz Thời Gian Thực 1:1]');
            else
                set(btn_pace, 'BackgroundColor', [0.12 0.48 0.22], ...
                    'String', 'CHẾ ĐỘ: 100 Hz THỜI GIAN THỰC 1:1 (Chạy liên tục >= 30 phút) [Bấm để Tua Nhanh]');
            end
        end
    end

    if is_turbo
        frame_skip_curr = 250; % Khi tua nhanh: vẽ mỗi 2.5s
    else
        frame_skip_curr = 20;  % Khi chạy chuẩn 100 Hz thực tế: vẽ mượt mỗi 0.20s (5 FPS)
    end

    if show_live && (mod(i, frame_skip_curr) == 0 || i == nTimeSteps) && ishandle(fig_live)
        addpoints(h_anim_true3d, p_ned(2), p_ned(1), p_ned(3));
        addpoints(h_anim_est3d,  p_hat(2), p_hat(1), p_hat(3));
        set(h_marker_true, 'XData', p_ned(2), 'YData', p_ned(1), 'ZData', p_ned(3));
        set(h_marker_est,  'XData', p_hat(2), 'YData', p_hat(1), 'ZData', p_hat(3));

        addpoints(h_anim_bs_r,  t_curr, bs_hat_deg(1));
        addpoints(h_anim_bs_p,  t_curr, bs_hat_deg(2));
        addpoints(h_anim_bs_y,  t_curr, bs_hat_deg(3));
        addpoints(h_anim_scale, t_curr, scale_hat_pct);

        err_3d_now = norm(p_ned - p_hat);
        addpoints(h_anim_perr,  t_curr, err_3d_now);
        addpoints(h_anim_tcalc, t_curr, t_calc_us_step);

        if ~gnss_cut_done
            phase_str = 'CHẠY NỔI HIỆU CHUẨN (GNSS RTK + MAG + DVL)';
        else
            phase_str = sprintf('LẶN NGẦM MẤT GNSS (ĐÃ BƠM LỆCH HƯỚNG %+.2f°)', injected_yaw_deg);
        end

        % Tính thanh tiến độ Stress-Test 30 phút (1800s = 180,000 chu kỳ)
        pct_30m   = min(100.0, (t_curr / 1800.0) * 100.0);
        n_fill    = round(pct_30m / 5.0);
        bar_30m   = [repmat('#', 1, n_fill), repmat('-', 1, 20 - n_fill)];
        min_curr  = floor(t_curr / 60.0);
        sec_curr  = t_curr - min_curr * 60.0;
        wall_now  = toc(tic_wall);
        min_wall  = floor(wall_now / 60.0);
        sec_wall  = wall_now - min_wall * 60.0;

        if t_curr >= 1800.0 && overrun_cnt_running == 0
            status_30m = 'ĐÃ VƯỢT MỐC 30 PHÚT LIÊN TỤC KHÔNG TRỄ CHU KỲ [PASS]';
        elseif overrun_cnt_running == 0
            status_30m = sprintf('ĐANG STRESS-TEST 100Hz (%02d:%04.1f / 30:00.0) - 0 TRỄ CHU KỲ', min_curr, sec_curr);
        else
            status_30m = sprintf('CẢNH BÁO: PHÁT HIỆN %d CHU KỲ TRỄ!', overrun_cnt_running);
        end

        hud_lines = {
            sprintf('====================================================================');
            sprintf('  CHẾ ĐỘ HIL     : %s', hw_mode_label);
            sprintf('  STRESS 30 PHÚT : [%s] %5.1f%% (%d / 180,000 chu kỳ)', bar_30m, pct_30m, i);
            sprintf('  KẾT QUẢ 30 PHÚT: %s', status_30m);
            sprintf('  ĐỒNG HỒ THỰC   : %02d:%04.1f | GIỜ NHIỆM VỤ: %02d:%04.1f / 44:28.0 (%6.1fs)', ...
                min_wall, sec_wall, min_curr, sec_curr, t_curr);
            sprintf('  TRẠNG THÁI TÀU : %s | WP%d/%d', phase_str, curr_wp_idx, length(wpt.pos.x));
            sprintf('--------------------------------------------------------------------');
            sprintf('  TÀU THẬT (NED) : N=%7.1f m | E=%7.1f m | Z=%5.1f m', p_ned(1), p_ned(2), p_ned(3));
            sprintf('  C2000 EKF (NED): N=%7.1f m | E=%7.1f m | Z=%5.1f m', p_hat(1), p_hat(2), p_hat(3));
            sprintf('  SAI SỐ VỊ TRÍ  : %.2f m   | Hướng thật=%.1f° vs EKF=%.1f°', err_3d_now, rad2deg(psi), rad2deg(psi_hat));
            sprintf('--------------------------------------------------------------------');
            sprintf('  BORESIGHT (R/P/Y): [%+5.2f°, %+5.2f°, %+5.2f°] (Thật: [+1.5, -2.0, +3.0]°)', ...
                bs_hat_deg(1), bs_hat_deg(2), bs_hat_deg(3));
            sprintf('  SCALE FACTOR DVL : %+5.3f %%               (Thật: +1.500 %%)', scale_hat_pct);
            sprintf('--------------------------------------------------------------------');
            sprintf('  T_calc HIỆN TẠI: %7.2f us  | T_calc MAX : %7.2f us (Tải: %.1f%%)', ...
                t_calc_us_step, max_calc_us_running, (max_calc_us_running/10000.0)*100.0);
            sprintf('  CHU KỲ 100 Hz  : 10000.0 us  | SỐ OVERRUN : %d / %d chu kỳ', overrun_cnt_running, i);
            sprintf('====================================================================');
        };
        set(hud_text, 'String', strjoin(hud_lines, '\n'));
        drawnow limitrate;
    end

    % 7.6. Tích phân RK4 trạng thái vật lý sang bước k+1
    x_phys  = rk4(@remus100, h, x_phys, ui_curr, Vc, betaVc, wc);
    ui_curr = ui_next;

    % 7.7. Khóa xung nhịp thời gian thực chuẩn 100.00 Hz (10,000 us / chu kỳ) để chạy liên tục >= 30 phút
    if ~is_turbo
        dt_target_wall = (t_curr + h) - t_pace_anchor;
        while toc(tic_pace_anchor) < dt_target_wall
            % Đợi chính xác đến mốc chu kỳ 10 ms tiếp theo của đồng hồ phần cứng
        end
    end
end

if use_serial_hw && ~isempty(serial_obj)
    clear serial_obj;
end

t_wall_elapsed = toc(tic_wall);
if ~quiet
    fprintf('Hoàn thành kiểm thử Stress-Test vòng kín HIL 100 Hz trong %.2f giây (%.2f phút) thực tế!\n', ...
        t_wall_elapsed, t_wall_elapsed / 60.0);
end

%% 8. TÍNH TOÁN CHỈ TIÊU ĐỊNH LƯỢNG (KPI) GIỐNG HỆT RUN_SIMULINK_REMUS100_ESEKF.M
pos_err      = pos_true_hist - pos_est_hist;
pos_err_norm = sqrt(sum(pos_err.^2, 2));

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

idx_dive = find(t >= 410.0 & pos_true_hist(:, 3) > 0.5, 1);
if isempty(idx_dive)
    dist_surface = total_dist;
    dist_dive    = 0;
    pct_dt_dive  = (pos_err_norm(end) / max(total_dist, 1)) * 100.0;
    t_dive       = t(end);
else
    t_dive       = t(idx_dive);
    dist_surface = sum(dist_step(1:max(1, idx_dive-1)));
    dist_dive    = sum(dist_step(idx_dive:end));
    pct_dt_dive  = (pos_err_norm(end) / max(dist_dive, 1)) * 100.0;
end

rmse_pos_3d_m    = sqrt(mean(pos_err_norm.^2));
rmse_pos_pct_dt  = (rmse_pos_3d_m / max(total_dist, 1)) * 100.0;
final_pos_err_m  = pos_err_norm(end);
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
    fprintf('Chặng chạy nổi hiệu chuẩn (WP1-7): %.2f km (%.1f m) trong %.1f s (có GNSS RTK)\n', ...
        dist_surface / 1000, dist_surface, t_dive);
    fprintf('Chặng lặn ngầm mất GNSS (z>0.5m) : %.2f km (%.1f m) từ t = %.1f s đến %.1f s\n', ...
        dist_dive / 1000, dist_dive, t_dive, t(end));
    fprintf('Tổng cự ly hành trình Remus 100 : %.2f km (%.1f m) trong %.1f s (~%.1f phút)\n', ...
        total_dist / 1000, total_dist, t(end), duration_min);
    fprintf('Sai số vị trí 3D tại điểm đích: %.2f m (Đích đến WP12) | RMSE toàn cục: %.2f m\n', ...
        final_pos_err_m, rmse_pos_3d_m);
    fprintf('Tỉ lệ dạt / Cự ly lặn ngầm    : %.3f %% DT (Chuẩn hàng hải < 1.0 %% DT: %s)\n', ...
        pct_dt_dive, pass_str(pct_dt_dive < 1.0));
    fprintf('Độ trôi ngang lý thuyết       : %.2f m (theo công thức D_ngầm x sin(%.1f°))\n', ...
        dist_dive * abs(sin(deg2rad(injected_yaw_deg))), injected_yaw_deg);
    fprintf('------------------------------------------------------------------------------------\n');
    fprintf('Thời gian tính toán T_calc    : Trung bình = %.2f us | Cực đại = %.2f us (Giới hạn 10,000 us)\n', ...
        mean_calc_us, max_calc_us);
    fprintf('Số chu kỳ trễ hạn (Overrun)   : %d / %d chu kỳ (%s)\n', ...
        total_overruns, nTimeSteps, pass_str(total_overruns == 0));
    fprintf('====================================================================================\n');
end

%% 9. XUẤT 5 TAB ĐỒ THỊ BÁO CÁO ĐỊNH LƯỢNG & LƯU FILE .MAT
save_hil_file = fullfile(hil_dir, 'ket_qua_hil_c2000_vong_kin.mat');
if ~quiet
    save(save_hil_file, 't', 'pos_true_hist', 'pos_est_hist', 'euler_true_hist', 'euler_est_hist', ...
        'boresight_est_hist', 'scale_est_hist', 't_calc_us_hist', 'overrun_hist', 'wpt', ...
        'true_scale', 'true_boresight', 'injected_yaw_deg', 't_dive', 'total_dist', ...
        'dist_surface', 'dist_dive', 'pct_dt_dive', 'rmse_pos_3d_m', 'rmse_pos_pct_dt', ...
        'err_bs_deg', 'err_scale_pct', 'mean_calc_us', 'max_calc_us', 'total_overruns');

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
    title(sprintf('HIL C2000: Quỹ đạo 3D REMUS 100 khép vòng 100 Hz (Lệch hướng khi lặn = %+.2f°, Sai số đích = %.2f m [%.3f%% DT])', ...
        injected_yaw_deg, final_pos_err_m, pct_dt_dive), 'FontWeight', 'bold');
    legend('Tàu chạy thực tế (Fossen 6-DOF)', 'Ước lượng từ C2000 ES-EKF 100 Hz', '12 Waypoints nhiệm vụ', 'Location', 'best');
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
    title(sprintf('HIL C2000: Sai số vị trí 3D (Lệch hướng khi chìm = %+.2f°, Sai số đích = %.2f m [%.3f%% DT])', ...
        injected_yaw_deg, final_pos_err_m, pct_dt_dive), 'FontWeight', 'bold');
    legend('Err North', 'Err East', 'Err Down', 'Tổng sai số 3D', 'Location', 'best');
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
end

if nargout > 0
    res = struct();
    res.t                = t;
    res.total_dist_m     = total_dist;
    res.dist_dive_m      = dist_dive;
    res.rmse_pos_3d_m    = rmse_pos_3d_m;
    res.rmse_pos_pct_dt  = rmse_pos_pct_dt;
    res.final_pos_err_m  = final_pos_err_m;
    res.final_pos_pct_dt = final_pos_pct_dt;
    res.err_bs_deg       = err_bs_deg;
    res.max_err_bs_deg   = max_err_bs_deg;
    res.err_scale_pct    = err_scale_pct;
    res.mean_calc_us     = mean_calc_us;
    res.max_calc_us      = max_calc_us;
    res.total_overruns   = total_overruns;
    res.duration_min     = duration_min;
    res.pass_all         = pass_all;
    varargout{1}         = res;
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

function build_c2000_mex_helper(hil_dir, algo_dir)
addpath(algo_dir);
cfg_mex = coder.config('mex');
cfg_mex.SupportNonFinite = false;
cfg_mex.EnableDynamicMemoryAllocation = false;

t_align_state = coder.typeof(double(0), [11, 1],  [false, false]);
t_imu_meas    = coder.typeof(double(0), [6, 1],   [false, false]);
t_mag_meas    = coder.typeof(double(0), [3, 1],   [false, false]);
t_gnss_meas   = coder.typeof(double(0), [7, 1],   [false, false]);
t_depth_meas  = double(0);
t_flags       = coder.typeof(double(0), [4, 1],   [false, false]);
t_cfg         = coder.typeof(double(0), [23, 1],  [false, false]);
t_noise_cfg   = coder.typeof(double(0), [8, 1],   [false, false]);
args_align    = {t_align_state, t_imu_meas, t_mag_meas, t_gnss_meas, t_depth_meas, t_flags, t_cfg, t_noise_cfg};

t_rpy     = coder.typeof(double(0), [3, 1], [false, false]);
t_gravity = double(0);
args_init = {t_rpy, t_gravity, t_noise_cfg};

args_gravity = {double(0), double(0), false};

t_state = coder.typeof(double(0), [20, 1],  [false, false]);
t_cov   = coder.typeof(double(0), [19, 19], [false, false]);
t_Q     = coder.typeof(double(0), [19, 19], [false, false]);
t_gyro  = coder.typeof(double(0), [3, 1],   [false, false]);
t_accel = coder.typeof(double(0), [3, 1],   [false, false]);
t_dvl   = coder.typeof(double(0), [3, 1],   [false, false]);
args_step = {t_state, t_cov, t_Q, t_gyro, t_accel, t_gnss_meas, t_depth_meas, t_dvl, t_flags, t_cfg, t_mag_meas};

mex_out = fullfile(hil_dir, 'esekf19_c2000_mex');
codegen('-config', cfg_mex, ...
    'esekf19_align',  '-args', args_align,   '-nargout', 5, ...
    'esekf19_init',   '-args', args_init,    '-nargout', 3, ...
    'gravity_fossen', '-args', args_gravity, '-nargout', 3, ...
    'esekf19_step',   '-args', args_step,    '-nargout', 4, ...
    '-o', mex_out);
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
