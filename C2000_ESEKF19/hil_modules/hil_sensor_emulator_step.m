function [sens_state, meas_pkt] = hil_sensor_emulator_step(i, t_curr, prm, sens_state, ui_curr, gnss_cut_done)
%% HIL_SENSOR_EMULATOR_STEP.M
% Module 2: Mô phỏng động lực học 6-DOF REMUS 100 (Fossen) và tổ hợp cảm biến:
%   - IMU VN-210-S (100 Hz): Gia tốc kế 3 trục + Con quay 3 trục (Gauss-Markov bias + VRW/ARW)
%   - Áp kế đo sâu Bar10XT (5 Hz): Độ sâu thủy tĩnh p_D + nhiễu trắng
%   - DVL A125 (5 Hz): Vận tốc đáy biển chịu ảnh hưởng Scale Factor (+1.5%), Boresight ([1.5, -2.0, 3.0] deg) và cánh tay đòn
%   - Từ kế 3 trục (5 Hz): Vector từ trường khung thân (chịu nhiễu lệch hướng khi lặn ngầm)
%   - GNSS RTK (5 Hz): Vị trí & vận tốc NED khi tàu chạy nổi (bị cắt hoàn toàn khi lặn z > 0.5m)

x_phys = sens_state.x_phys;
[xdot_true, ~] = remus100(x_phys, ui_curr, prm.Vc, prm.betaVc, prm.wc);

v_body  = x_phys(1:3);
omega_b = x_phys(4:6);
p_ned   = x_phys(7:9);
phi     = x_phys(10);
theta   = x_phys(11);
psi     = x_phys(12);

cr = cos(phi);   sr = sin(phi);
cp = cos(theta); sp = sin(theta);
cy = cos(psi);   sy = sin(psi);
Cbn = [cp*cy, sr*sp*cy - cr*sy, cr*sp*cy + sr*sy; ...
       cp*sy, sr*sp*sy + cr*cy, cr*sp*sy - sr*cy; ...
       -sp,   sr*cp,            cr*cp];
v_ned = Cbn * v_body;

g0       = gravity_fossen(prm.lat_rad, p_ned(3), false);
g_b      = Cbn' * [0; 0; g0];
a_b      = xdot_true(1:3) + cross(omega_b, v_body);
cfg = prm.cfg;
w_en_ned = [v_ned(2)/(cfg(6) + cfg(9)); ...
    -v_ned(1)/(cfg(7) + cfg(9)); ...
    -v_ned(2)*cfg(8)/(cfg(6) + cfg(9))];
f_b_true = a_b - g_b + Cbn' * cross(2 * cfg(3:5) + w_en_ned, v_ned);

% 1. Cảm biến quán tính IMU 100 Hz
ins_spec = prm.ins_spec;
h        = prm.h;
sens_state.ba_inrun = sens_state.pa_imu * sens_state.ba_inrun + ...
    ins_spec.acc.bias_instab * sqrt(max(1 - sens_state.pa_imu^2, 0)) * randn(3, 1);
sens_state.bg_inrun = sens_state.pg_imu * sens_state.bg_inrun + ...
    ins_spec.gyro.bias_instab * sqrt(max(1 - sens_state.pg_imu^2, 0)) * randn(3, 1);

accel_meas = f_b_true + (sens_state.ba_turn_on + sens_state.ba_inrun) + (ins_spec.acc.vrw / sqrt(h)) * randn(3, 1);
gyro_meas  = omega_b + Cbn' * (cfg(3:5) + w_en_ned) + ...
    (sens_state.bg_turn_on + sens_state.bg_inrun) + (ins_spec.gyro.arw / sqrt(h)) * randn(3, 1);

% 2. Tổ hợp cảm biến phụ trợ 5 Hz (cập nhật mỗi 20 bước 100 Hz)
flags = [0; 0; 0; 0];
if mod(i, prm.dvl_step) == 0
    % (a) Áp kế đo sâu Bar10XT (5 Hz)
    sens_state.depth_buff = p_ned(3) + prm.bar_spec.sigma_depth_nominal * randn;
    flags(2) = 1;

    % (b) DVL A125 (5 Hz)
    if rand() >= prm.dvl_drop_prob
        v_at_dvl    = v_body + cross(omega_b, prm.lever_arm);
        v_dvl_clean = (1 + prm.true_scale) * (prm.Cbs_true * v_at_dvl);
        sigma_dvl   = prm.dvl_spec.noise_floor + prm.dvl_spec.noise_slope * norm(v_dvl_clean);
        sens_state.dvl_buff = v_dvl_clean + sigma_dvl * randn(3, 1);
        flags(3) = 1;
    end

    % (c) Từ kế 3 trục (5 Hz)
    is_sub_mag = (t_curr >= 410.0 && p_ned(3) > 0.5) || gnss_cut_done;
    if is_sub_mag && prm.injected_yaw_deg ~= 0
        psi_bias_rad = deg2rad(prm.injected_yaw_deg);
        R_z_bias = [cos(psi_bias_rad), -sin(psi_bias_rad), 0; ...
                    sin(psi_bias_rad),  cos(psi_bias_rad), 0; ...
                    0,                  0,                 1];
        m_true_body = Cbn' * (R_z_bias * sens_state.m_ned);
    else
        m_true_body = Cbn' * sens_state.m_ned;
    end
    sigma_mag = ins_spec.mag.noise_density / sqrt(prm.dt_dvl);
    sens_state.mag_buff = m_true_body + sigma_mag * randn(3, 1);
    flags(4) = 1;

    % (d) GNSS RTK (5 Hz)
    if ~(t_curr >= 410.0 && p_ned(3) > 0.5) && ~gnss_cut_done
        pos_noise = [ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_h * randn; ins_spec.gnss.pos_v * randn];
        vel_noise = ins_spec.gnss.vel * randn(3, 1);
        sens_state.gnss_buff = [p_ned + pos_noise; v_ned + vel_noise; -999.0];
        flags(1) = 1;
    else
        flags(1) = 0;
    end
end

meas_pkt = struct();
meas_pkt.p_ned      = p_ned;
meas_pkt.euler_true = [phi, theta, psi];
meas_pkt.accel_meas = accel_meas;
meas_pkt.gyro_meas  = gyro_meas;
meas_pkt.imu_meas   = [accel_meas; gyro_meas];
meas_pkt.depth_meas = sens_state.depth_buff;
meas_pkt.dvl_meas   = sens_state.dvl_buff;
meas_pkt.mag_meas   = sens_state.mag_buff;
meas_pkt.gnss_meas  = sens_state.gnss_buff;
meas_pkt.flags      = flags;
end
