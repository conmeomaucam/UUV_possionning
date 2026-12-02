function [prm, sens_state, ctrl_state] = hil_init_mission_params(project_root, sim_time, injected_yaw_deg, custom_cfg)
%% HIL_INIT_MISSION_PARAMS.M
% Module 1: Khởi tạo thông số nhiệm vụ 12 Waypoints, cấu hình cảm biến vật lý
% (INS/IMU VN-210-S 100 Hz, DVL A125 5 Hz, Áp kế Bar10XT 5 Hz, Từ kế 5 Hz, GNSS RTK 5 Hz)
% và tham số bộ điều khiển ALOS3D + ISMC cho hệ thống HIL C2000.

if nargin < 4 || isempty(custom_cfg)
    custom_cfg = struct();
end

run(fullfile(project_root, 'MISSION_PLANNER', 'kich_ban_mission.m'));
if isfield(custom_cfg, 'wpt') && ~isempty(custom_cfg.wpt)
    wpt = custom_cfg.wpt;
end

seed = get_field_default_local(custom_cfg, 'seed', 2026);
rng(seed);

prm = struct();
prm.wpt              = wpt;
if exist('mission_info', 'var')
    prm.mission_info = mission_info;
end
prm.h                = 0.01; % Chu kỳ lấy mẫu chuẩn 100.0 Hz (10,000 us)
prm.dt_dvl           = 0.20; % Chu kỳ cảm biến phụ trợ 5.0 Hz (mỗi 20 bước 100 Hz)
prm.dvl_step         = 20;
prm.sim_time         = sim_time;
prm.t                = (0:prm.h:sim_time)';
prm.nTimeSteps       = length(prm.t);
prm.injected_yaw_deg = injected_yaw_deg;

ins_spec = VN_210_S('spec');
dvl_spec = DVL_A125('spec');
bar_spec = Bar_10XT('spec', 'nominal');

prm.noise_mult    = get_field_default_local(custom_cfg, 'noise_mult', 1.0);
prm.dvl_drop_prob = get_field_default_local(custom_cfg, 'dvl_drop_prob', 0.0);
if prm.noise_mult ~= 1.0
    ins_spec.acc.vrw     = ins_spec.acc.vrw * prm.noise_mult;
    ins_spec.gyro.arw    = ins_spec.gyro.arw * prm.noise_mult;
    dvl_spec.noise_floor = dvl_spec.noise_floor * prm.noise_mult;
end

prm.ins_spec       = ins_spec;
prm.dvl_spec       = dvl_spec;
prm.bar_spec       = bar_spec;
prm.true_scale     = get_field_default_local(custom_cfg, 'true_scale', 0.015);                        % +1.5%
prm.true_boresight = get_field_default_local(custom_cfg, 'true_boresight', deg2rad([1.5; -2.0; 3.0])); % [1.5; -2.0; 3.0] deg
prm.lever_arm      = [0.5; -0.1; 0.2];
prm.lat_rad        = deg2rad(20.72);
prm.gravity        = gravity_fossen(prm.lat_rad, 0, false);
prm.Cbs_true       = rodrigues_so3_local(-prm.true_boresight);

prm.Vc     = get_field_default_local(custom_cfg, 'Vc_init', 0.5);
prm.betaVc = deg2rad(150);
prm.wc     = 0.0;

prm.noise_cfg = [ins_spec.acc.vrw; ins_spec.gyro.arw; ins_spec.acc.bias_instab; ...
                 ins_spec.acc.bias_tau; ins_spec.gyro.bias_rw; 1e-5; 1e-5; prm.h];

cfg = zeros(23, 1);
cfg(1)     = prm.h;
cfg(2)     = prm.gravity;
cfg(3:5)   = 7.292115e-5 * [cos(prm.lat_rad); 0; -sin(prm.lat_rad)];
cfg(6)     = 6378137.0;
cfg(7)     = 6356752.3;
cfg(8)     = tan(prm.lat_rad);
cfg(9)     = 0;
cfg(10:12) = prm.lever_arm;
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
prm.cfg    = cfg;

% Thông số bộ điều khiển ALOS3D & ISMC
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
prm.ctrl_prm       = ctrl_prm;

% Khởi tạo trạng thái cảm biến
psi0 = atan2(wpt.pos.y(2) - wpt.pos.y(1), wpt.pos.x(2) - wpt.pos.x(1));
sens_state = struct();
sens_state.x_phys     = [1.5; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; psi0];
sens_state.ba_inrun   = ins_spec.acc.bias_instab * randn(3, 1);
sens_state.bg_inrun   = ins_spec.gyro.bias_instab * randn(3, 1);
sens_state.ba_turn_on = get_field_default_local(custom_cfg, 'ba_true', [0.008; -0.012; 0.006]);
sens_state.bg_turn_on = get_field_default_local(custom_cfg, 'bg_true', [deg2rad(0.2)/3600; -deg2rad(0.15)/3600; deg2rad(0.3)/3600]);
sens_state.pa_imu     = exp(-prm.h / ins_spec.acc.bias_tau);
sens_state.pg_imu     = exp(-prm.h / ins_spec.gyro.bias_tau);

F_mag   = ins_spec.mag.field_total;
I_mag   = ins_spec.mag.inclination;
D_mag   = ins_spec.mag.declination;
H_horiz = F_mag * cos(I_mag);
sens_state.m_ned      = [H_horiz * cos(D_mag); H_horiz * sin(D_mag); F_mag * sin(I_mag)];
sens_state.dvl_buff   = zeros(3, 1);
sens_state.depth_buff = 0.0;
sens_state.gnss_buff  = [0; 0; 0; 0; 0; 0; -999.0];
sens_state.mag_buff   = zeros(3, 1);

% Khởi tạo trạng thái bộ điều khiển
ctrl_state = struct();
ctrl_state.psi_d       = psi0;
ctrl_state.r_d         = 0;
ctrl_state.theta_d     = 0;
ctrl_state.q_d         = 0;
ctrl_state.theta_int   = 0;
ctrl_state.n_p         = 1300;
ctrl_state.curr_wp_idx = 1;
ctrl_state.ui_curr     = [0; 0; 1300];
end

function val = get_field_default_local(s, fname, default_val)
if isstruct(s) && isfield(s, fname) && ~isempty(s.(fname))
    val = s.(fname);
else
    val = default_val;
end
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
