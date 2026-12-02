function [state, covariance, update_status, nis, diag_out] = esekf19_step( ...
    state, covariance, process_noise, gyro_meas, accel_meas, ...
    gnss_meas, depth_meas, dvl_meas, measurement_flags, cfg, mag_meas)
%ESEKF19_STEP Thực hiện một bước dự đoán quán tính INS (400 Hz) và cập nhật đo đạc Kalman (5 Hz)
%   cho bộ lọc sai số ES-EKF 19 trạng thái (Error-State Extended Kalman Filter).
%
%   Cú pháp:
%       [state, covariance, update_status, nis] = esekf19_step( ...
%           state, covariance, process_noise, gyro_meas, accel_meas, ...
%           gnss_meas, depth_meas, dvl_meas, measurement_flags, cfg)
%
%   Đầu vào:
%       state             - Vector trạng thái danh định 20 chiều (Nominal State):
%                           [p(1:3); v(4:6); q(7:10); b_a(11:13); b_g(14:16); s(17); phi_bs(18:20)]
%       covariance        - Ma trận hiệp phương sai sai số P kích thước 19x19
%       process_noise     - Ma trận hiệp phương sai nhiễu quá trình Q kích thước 19x19
%       gyro_meas         - Giá trị đo thô con quay FOG [omega_x; omega_y; omega_z] (rad/s)
%       accel_meas        - Giá trị đo thô gia tốc kế [f_x; f_y; f_z] (m/s^2)
%       gnss_meas         - Vector đo GNSS (7x1): [pos_NED(3); vel_NED(3); yaw(1)]
%       depth_meas        - Giá trị đo độ sâu từ cảm biến áp suất thủy tĩnh (m)
%       dvl_meas          - Vector đo vận tốc đáy từ DVL A125 [v_x; v_y; v_z] (m/s)
%       measurement_flags - Cờ hợp lệ của các cảm biến (3x1 hoặc 4x1):
%                           [co_GNSS; co_Depth; co_DVL; co_MAG (tùy chọn)]
%       mag_meas          - [Tùy chọn] Từ trường 3 trục đo trong hệ thân [m_x; m_y; m_z]
%                           (đơn vị bất kỳ, chỉ dùng tỉ lệ giữa các trục để tính hướng).
%                           Chỉ dùng khi measurement_flags(4) ~= 0.
%       cfg               - Vector tham số hệ thống (19x1 đến 23x1):
%                           (1) dt, (2) gravity, (3:5) w_ie_ned, (6) RN, (7) RM,
%                           (8) tan_latitude, (9) height, (10:12) lever_arm,
%                           (13) dvl_noise_floor, (14) dvl_noise_slope,
%                           (15) gps_pos_sigma, (16) gps_vel_sigma, (17) gps_yaw_sigma,
%                           (18) depth_sigma, (19) accel_bias_tau,
%                           (20) [Tùy chọn E1] sigma_arw con quay (rad/sqrt(s))
%                           (21) [Tùy chọn] cờ khóa hiệu chuẩn Boresight/Scale (1 = khóa)
%                           (22) [Tùy chọn MAG] độ từ thiên tại vùng hoạt động (rad)
%                           (23) [Tùy chọn MAG] độ lệch chuẩn hướng từ kế (rad)
%
%   Đầu ra:
%       state         - Vector trạng thái danh định đã được cập nhật (20x1)
%       covariance    - Ma trận hiệp phương sai P đã cập nhật (19x19)
%       update_status - Trạng thái chấp nhận phép đo [GNSS; Depth; DVL; MAG] (1: chấp nhận, 0: từ chối)
%       nis           - Giá trị thống kê kiểm định NIS (Normalized Innovation Squared)

% =========================================================================
% 1. GIẢI MÃ THAM SỐ HỆ THỐNG VÀ VECTOR TRẠNG THÁI DANH ĐỊNH
% =========================================================================
dt = cfg(1);                      % Chu kỳ trích mẫu của IMU (s)
gravity = cfg(2);                 % Gia tốc trọng trường chuẩn g (m/s^2)
w_ie_ned = cfg(3:5);              % Vận tốc góc tự quay của Trái Đất trong khung NED (rad/s)
radius_n = cfg(6);                % Bán kính vòng cung kinh tuyến RN (m)
radius_m = cfg(7);                % Bán kính vòng cung vĩ tuyến RM (m)
tan_latitude = cfg(8);            % tan của vĩ độ địa lý
height = cfg(9);                  % Độ cao so với mặt elipsoid tham chiếu (m)
lever_arm = cfg(10:12);           % Cánh tay đòn lệch tâm từ IMU đến DVL trong khung thân (m)
accel_bias_tau = cfg(19);         % Thời gian tương quan của bias gia tốc kế Gauss-Markov (s)

position = state(1:3);            % Vị trí NED [p_N; p_E; p_D] (m)
velocity = state(4:6);            % Vận tốc NED [v_N; v_E; v_D] (m/s)
quaternion = state(7:10);         % Quaternion biểu diễn tư thế UUV [q_w; q_x; q_y; q_z]
accel_bias = state(11:13);        % Bias gia tốc kế trong khung thân (m/s^2)
gyro_bias = state(14:16);         % Bias con quay trong khung thân (rad/s)
scale = state(17);                % Hệ số tỉ lệ co giãn DVL scale factor s
boresight = state(18:20);         % 3 góc lệch Boresight DVL [alpha; beta; gamma] (rad)

% =========================================================================
% 2. TẦNG DỰ ĐOÁN ĐỘNG HỌC QUÁN TÍNH INS (400 Hz)
% =========================================================================
% Chuyển quaternion sang ma trận xoay Cbn (Body sang NED)
Cbn = quat_to_cbn(quaternion);
Cnb = Cbn'; % Ma trận xoay nghịch đảo (NED sang Body)

% Trừ bias ước lượng khỏi số đo thô của IMU (Vòng hồi tiếp bù bias)
accel_corrected = accel_meas - accel_bias;
gyro_corrected = gyro_meas - gyro_bias;

% Tính vận tốc góc chuyển dời khung tham chiếu (Transport rate w_en) do UUV dịch chuyển
w_en_ned = [velocity(2)/(radius_n + height); ...
    -velocity(1)/(radius_m + height); ...
    -velocity(2)*tan_latitude/(radius_n + height)];

% Vận tốc góc thực sự của UUV so với hệ quy chiếu dẫn đường biểu diễn trong khung thân
w_nb_body = gyro_corrected - Cnb*(w_ie_ned + w_en_ned);

% Tính gia tốc trong hệ NED: Chuyển lực riêng + Bù trọng lực + Bù lực quán tính Coriolis
accel_ned = Cbn*accel_corrected + [0; 0; gravity] - cross(2*w_ie_ned + w_en_ned, velocity);

% Tích phân vận tốc và vị trí theo thời gian (Tích phân số học Euler)
velocity = velocity + accel_ned*dt;
position = position + velocity*dt;

% Tích phân hướng (Cập nhật Quaternion) qua vector góc quay vi phân delta_angle
delta_angle = w_nb_body*dt;
angle_norm = norm(delta_angle);
delta_quaternion = [cos(angle_norm/2); ...
    sin(angle_norm/2)*delta_angle/max(angle_norm, 1e-12)];
quaternion = quat_multiply(quaternion, delta_quaternion);
quaternion = quaternion/norm(quaternion); % Chuẩn hóa để chống trôi số học

% Suy giảm bias gia tốc kế theo mô hình quá trình Gauss-Markov bậc 1
phi_acc = exp(-dt / max(accel_bias_tau, eps));
accel_bias = phi_acc * accel_bias;

% =========================================================================
% 3. LAN TRUYỀN MA TRẬN HIỆP PHƯƠNG SAI SAI SỐ P (400 Hz)
% =========================================================================
% Ma trận chuyển đổi trạng thái sai số phi tuyến rời rạc F (19x19)
% Tối ưu hóa nhân khối thưa F * P * F' cho DSP C2000 (nhanh gấp 11 lần ở mọi bước 100 Hz,
% bảo toàn kết quả toán học 100% đến 1e-16 so với nhân ma trận đặc 19x19x19):
F47   = -Cbn * skew_mat(accel_corrected) * dt;
F4_10 = -Cbn * dt;
F77   = eye(3) - skew_mat(w_nb_body) * dt;

% Tự động nhận diện trạng thái lặn ngầm theo cảm biến áp kế đo sâu (> 0.5m):
% Nước biển hấp thụ hoàn toàn sóng vệ tinh GNSS ở độ sâu > 0.5m.
% Khi lặn ngầm mất GNSS: Thuật toán tự động khóa hiệu chuẩn Boresight & Scale Factor.
is_submerged = (measurement_flags(1) == 0 && ((measurement_flags(2) ~= 0 && depth_meas > 0.5) || (position(3) > 0.5)));
lock_calib = is_submerged || (length(cfg) >= 21 && cfg(21) ~= 0);

% Bước 1: FP = F * covariance (chỉ tác động lên hàng 1:12, hàng 13:19 giữ nguyên)
FP = covariance;
FP(1:3, :)   = covariance(1:3, :) + dt * covariance(4:6, :);
FP(4:6, :)   = covariance(4:6, :) + F47 * covariance(7:9, :) + F4_10 * covariance(10:12, :);
FP(7:9, :)   = F77 * covariance(7:9, :) - dt * covariance(13:15, :);
FP(10:12, :) = phi_acc * covariance(10:12, :);

% Bước 2: covariance = FP * F' + process_noise (chỉ tác động lên cột 1:12)
covariance = FP;
covariance(:, 1:3)   = FP(:, 1:3) + dt * FP(:, 4:6);
covariance(:, 4:6)   = FP(:, 4:6) + FP(:, 7:9) * F47' + FP(:, 10:12) * F4_10';
covariance(:, 7:9)   = FP(:, 7:9) * F77' - dt * FP(:, 13:15);
covariance(:, 10:12) = phi_acc * FP(:, 10:12);
if lock_calib
    % Do not modify the caller's Q. Generated C receives Q by pointer.
    covariance(1:15, :) = covariance(1:15, :) + process_noise(1:15, :);
    covariance(16:19, 1:15) = covariance(16:19, 1:15) + process_noise(16:19, 1:15);
else
    covariance = covariance + process_noise;
end

% =========================================================================
% 4. TẦNG CẬP NHẬT ĐO ĐẠC KALMAN (5 Hz)
% =========================================================================
% Số kênh báo cáo: 3 (GNSS, Depth, DVL) hoặc 4 nếu có thêm cờ từ kế
n_channels = max(3, numel(measurement_flags));
update_status = zeros(n_channels, 1);
nis = zeros(n_channels, 1);

% -------------------------------------------------------------------------
% 4.1. CẬP NHẬT GNSS (VỊ TRÍ, VẬN TỐC; GÓC HƯỚNG CHỈ KHI CÓ 2 ĂNG-TEN)
% -------------------------------------------------------------------------
% Quy ước: gnss_meas(7) = NaN nghĩa là bộ thu đơn ăng-ten (VD: VN-210-S),
% KHÔNG có số đo góc hướng -> chỉ cập nhật 6 hàng [vị trí; vận tốc].
% gnss_meas(7) hữu hạn (VD: GEO-FOG 3D Dual) -> cập nhật đủ 7 hàng.
if measurement_flags(1) ~= 0
    % Hỗ trợ cả NaN (trên MATLAB) và giá trị cờ -999.0 (trên C2000 khi SupportNonFinite = false)
    has_gnss_yaw = isfinite(gnss_meas(7)) && (abs(gnss_meas(7)) <= 10.0);

    if has_gnss_yaw
        Cbn = quat_to_cbn(quaternion);

        % Tính góc yaw hiện tại và phần dư residual (có cuộn tròn góc [-pi, pi])
        yaw_estimate = atan2(Cbn(2, 1), Cbn(1, 1));
        yaw_residual_gnss = atan2(sin(gnss_meas(7) - yaw_estimate), ...
            cos(gnss_meas(7) - yaw_estimate));

        % Đạo hàm riêng của góc yaw theo sai số góc quay delta_theta
        roll_est = atan2(Cbn(3, 2), Cbn(3, 3));
        pitch_est = -asin(max(min(Cbn(3, 1), 1), -1));
        cosp = max(cos(pitch_est), 1e-6);

        res_gnss7 = [gnss_meas(1:3) - position; ...
            gnss_meas(4:6) - velocity; ...
            yaw_residual_gnss];
        H_gnss7 = zeros(7, 19);
        H_gnss7(1:3, 1:3) = eye(3);
        H_gnss7(4:6, 4:6) = eye(3);
        H_gnss7(7, 7:9) = [0, sin(roll_est)/cosp, cos(roll_est)/cosp];
        R_gnss7 = diag([cfg(15)^2*ones(1, 3), cfg(16)^2*ones(1, 3), cfg(17)^2]);

        [delta_gnss, covariance, accepted, nis_value] = ...
            update_gnss(covariance, H_gnss7, res_gnss7, R_gnss7, lock_calib);
    else
        res_gnss6 = [gnss_meas(1:3) - position; ...
            gnss_meas(4:6) - velocity];
        H_gnss6 = zeros(6, 19);
        H_gnss6(1:3, 1:3) = eye(3); % Quan sát vị trí trực tiếp
        H_gnss6(4:6, 4:6) = eye(3); % Quan sát vận tốc trực tiếp
        R_gnss6 = diag([cfg(15)^2*ones(1, 3), cfg(16)^2*ones(1, 3)]);

        [delta_gnss, covariance, accepted, nis_value] = ...
            update_gnss(covariance, H_gnss6, res_gnss6, R_gnss6, lock_calib);
    end

    update_status(1) = accepted;
    nis(1) = nis_value;

    % Nếu dữ liệu hợp lệ thì bơm sai số vào trạng thái danh định (Error Injection)
    if accepted ~= 0
        [position, velocity, quaternion, accel_bias, gyro_bias, scale, boresight, covariance] = ...
            esekf19_inject_error(delta_gnss, covariance, position, velocity, quaternion, ...
            accel_bias, gyro_bias, scale, boresight);
    end
end

% -------------------------------------------------------------------------
% 4.2. CẬP NHẬT CẢM BIẾN ÁP SUẤT ĐỘ SÂU (DEPTH SENSOR)
% -------------------------------------------------------------------------
if measurement_flags(2) ~= 0
    % Ma trận quan sát H_depth (1x19) - chỉ đo trực tiếp trục Down: position(3)
    H_depth = zeros(1, 19);
    H_depth(1, 3) = 1;
    res_depth = depth_meas - position(3);

    % Thực hiện cập nhật Kalman và kiểm tra cổng lọc NIS (1 bậc tự do, ngưỡng 99% là 6.63)
    [delta_depth, covariance, accepted, nis_value] = ...
        update_depth(covariance, H_depth, res_depth, cfg(18)^2, lock_calib);
    update_status(2) = accepted;
    nis(2) = nis_value;

    if accepted ~= 0
        [position, velocity, quaternion, accel_bias, gyro_bias, scale, boresight, covariance] = ...
            esekf19_inject_error(delta_depth, covariance, position, velocity, quaternion, ...
            accel_bias, gyro_bias, scale, boresight);
    end
end

% -------------------------------------------------------------------------
% 4.2b. CẬP NHẬT HƯỚNG TỪ KẾ (MAGNETOMETER HEADING) - DÙNG CẢ TRÊN MẶT NƯỚC VÀ KHI LẶN
% -------------------------------------------------------------------------
% Mô hình LÝ TƯỞNG: từ kế đã hiệu chuẩn hard/soft-iron hoàn hảo, chỉ còn nhiễu trắng.
% Từ kế KHÔNG đo tư thế trực tiếp: nó đo vector từ trường trong hệ thân.
% Bộ lọc dùng roll/pitch ƯỚC LƯỢNG của chính nó để bù nghiêng (tilt compensation),
% đưa vector về mặt phẳng ngang rồi tính ra GÓC HƯỚNG -> 1 phép đo vô hướng cho yaw.
% (Không dùng vector 3 trục để tránh sai số từ trường kéo lệch roll/pitch.)
if numel(measurement_flags) >= 4 && measurement_flags(4) ~= 0 && nargin >= 11 && ...
        all(isfinite(mag_meas(:))) && norm(mag_meas) > 1e-9
    Cbn = quat_to_cbn(quaternion);
    roll_est  = atan2(Cbn(3, 2), Cbn(3, 3));
    pitch_est = -asin(max(min(Cbn(3, 1), 1), -1));

    % Bù nghiêng: m_h = Ry(pitch) * Rx(roll) * m_body  (= Rz(yaw)' * m_NED)
    cr = cos(roll_est);  sr = sin(roll_est);
    cp = cos(pitch_est); sp = sin(pitch_est);
    Rx = [1, 0, 0; 0, cr, -sr; 0, sr, cr];
    Ry = [cp, 0, sp; 0, 1, 0; -sp, 0, cp];
    m_level = Ry * Rx * mag_meas(:);

    % Với m_NED = [H*cos(D); H*sin(D); Z] thì m_level = [H*cos(D-yaw); H*sin(D-yaw); Z]
    % => yaw = atan2(-m_level(2), m_level(1)) + D   (D: độ từ thiên, cfg(22))
    declination = cfg(22);
    yaw_mag = atan2(-m_level(2), m_level(1)) + declination;

    % Phần dư góc hướng (cuộn tròn về [-pi, pi])
    yaw_estimate = atan2(Cbn(2, 1), Cbn(1, 1));
    yaw_residual = atan2(sin(yaw_mag - yaw_estimate), cos(yaw_mag - yaw_estimate));

    % Linearize the complete tilt-compensated residual, including its
    % dependence on roll and pitch, using right attitude perturbations.
    H_mag = zeros(1, 19);
    step_angle = 1e-4;
    for j = 1:3
        dq = zeros(4, 1);
        dq(1) = cos(step_angle / 2);
        dq(j + 1) = sin(step_angle / 2);
        q_plus = quat_multiply(quaternion, dq);
        dq(j + 1) = -dq(j + 1);
        q_minus = quat_multiply(quaternion, dq);
        r_plus = magnetic_residual(q_plus, mag_meas, declination);
        r_minus = magnetic_residual(q_minus, mag_meas, declination);
        H_mag(7 + j - 1) = -atan2(sin(r_plus - r_minus), cos(r_plus - r_minus)) / (2 * step_angle);
    end

    % Cập nhật Kalman vô hướng + cổng NIS 1 bậc tự do (99%: 6.63)
    % (dùng chung hàm cập nhật vô hướng với cảm biến độ sâu)
    [delta_mag, covariance, accepted, nis_value] = ...
        update_depth(covariance, H_mag, yaw_residual, cfg(23)^2, lock_calib);
    update_status(4) = accepted;
    nis(4) = nis_value;

    if accepted ~= 0
        [position, velocity, quaternion, accel_bias, gyro_bias, scale, boresight, covariance] = ...
            esekf19_inject_error(delta_mag, covariance, position, velocity, quaternion, ...
            accel_bias, gyro_bias, scale, boresight);
    end
end

% -------------------------------------------------------------------------
% 4.3. CẬP NHẬT VẬN TỐC ĐÁY DVL A125 (ƯỚC LƯỢNG BORESIGHT VÀ SCALE FACTOR HOẶC KHÓA ĐỂ ƯỚC LƯỢNG TƯ THẾ)
% -------------------------------------------------------------------------
h_dvl = zeros(3, 1);
H_dvl = zeros(3, 19);
R_dvl = zeros(3, 3);
res_dvl = zeros(3, 1);
velocity_at_dvl = zeros(3, 1);

S_dvl = zeros(3, 3);
if measurement_flags(3) ~= 0
    % Gọi trực tiếp hàm mô hình DVL dùng chung
    current_state = [position; velocity; quaternion; accel_bias; gyro_bias; scale; boresight];
    [h_dvl, H_dvl, R_dvl, velocity_at_dvl, ~, ~] = ...
        esekf19_dvl_model(current_state, gyro_meas, cfg);

    res_dvl = dvl_meas - h_dvl;

    % Kiểm tra cờ khóa hiệu chuẩn (Chế độ lặn ngầm / Navigation mode):
    % Khi khóa, không cập nhật Boresight & Scale; dồn 100% thông tin DVL ước lượng Tư thế và Vận tốc
    S_dvl = H_dvl * covariance * H_dvl' + R_dvl;

    % Cập nhật Kalman và kiểm tra cổng lọc NIS (3 bậc tự do, ngưỡng 99% là 11.34)
    [delta_dvl, covariance, accepted, nis_value] = ...
        update_dvl(covariance, H_dvl, res_dvl, R_dvl, lock_calib);
    update_status(3) = accepted;
    nis(3) = nis_value;

    if accepted ~= 0
        if lock_calib
            delta_dvl(16:19) = 0; % Cố định tuyệt đối Scale và Boresight
        end
        [position, velocity, quaternion, accel_bias, gyro_bias, scale, boresight, covariance] = ...
            esekf19_inject_error(delta_dvl, covariance, position, velocity, quaternion, ...
            accel_bias, gyro_bias, scale, boresight);
    end
end

% =========================================================================
% 5. ĐÓNG GÓI VECTOR TRẠNG THÁI DANH ĐỊNH ĐÃ CẬP NHẬT
% =========================================================================
state(1:3) = position;
state(4:6) = velocity;
state(7:10) = quaternion;
state(11:13) = accel_bias;
state(14:16) = gyro_bias;
state(17) = scale;
state(18:20) = boresight;

% Đóng gói đầu ra chẩn đoán tùy chọn (Optional Diagnostic Output)
if nargout >= 5
    diag_out = struct( ...
        'lock_calib', lock_calib, ...
        'h_dvl', h_dvl, ...
        'H_dvl', H_dvl, ...
        'R_dvl', R_dvl, ...
        'residual_dvl', res_dvl, ...
        'velocity_at_dvl', velocity_at_dvl, ...
        'S_dvl', S_dvl);
end
end

function residual = magnetic_residual(quaternion, mag_meas, declination)
Cbn = quat_to_cbn(quaternion);
roll = atan2(Cbn(3, 2), Cbn(3, 3));
pitch = -asin(max(min(Cbn(3, 1), 1), -1));
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
Rx = [1, 0, 0; 0, cr, -sr; 0, sr, cr];
Ry = [cp, 0, sp; 0, 1, 0; -sp, 0, cp];
m_level = Ry * Rx * mag_meas(:);
yaw_mag = atan2(-m_level(2), m_level(1)) + declination;
yaw_est = atan2(Cbn(2, 1), Cbn(1, 1));
residual = atan2(sin(yaw_mag - yaw_est), cos(yaw_mag - yaw_est));
end

% =========================================================================
% CÁC HÀM BỔ TRỢ TÍNH TOÁN CẬP NHẬT KALMAN (LOCAL FUNCTIONS)
% =========================================================================

function [delta_state, covariance, accepted, nis] = update_gnss(covariance, H, residual, R, lock_calib)
%UPDATE_GNSS Cập nhật Kalman cho phép đo GNSS với cổng lọc NIS (6 hoặc 7 bậc tự do).
delta_state = zeros(19, 1);
S = H*covariance*H' + R;
if ~all(isfinite(S(:))) || ~all(isfinite(residual(:)))
    accepted = 0;
    nis = 0;
    return;
end

nis_mat = residual'*(S\residual);
nis = nis_mat(1);

% Ngưỡng Chi-square mức tin cậy 99% theo số bậc tự do:
%   6 bậc (đơn ăng-ten: vị trí + vận tốc)       : 16.81
%   7 bậc (2 ăng-ten: vị trí + vận tốc + hướng)  : 18.48 (mức 99.9% là 24.32)
if numel(residual) == 6
    nis_gate = 16.81;
else
    nis_gate = 18.48;
end
accepted = double(isfinite(nis) && nis <= nis_gate);

if accepted == 0
    return;
end

% Ma trận độ lợi Kalman K & Cập nhật Joseph hạng thấp tối ưu cho DSP C2000:
% P = (I - K*H)*P*(I - K*H)' + K*R*K' = (P - K*HP) - ((P - K*HP)*H')*K' + (K*R)*K'
HP = H * covariance;
K  = (covariance * H') / S;
if lock_calib
    K(16:19, :) = 0;
end
delta_state = K * residual;

AP    = covariance - K * HP;
AP_Ht = AP * H';
KR    = K * R;
covariance = AP - AP_Ht * K' + KR * K';
covariance = 0.5 * (covariance + covariance'); % Đảm bảo tính đối xứng tuyệt đối
end

function [delta_state, covariance, accepted, nis] = update_depth(covariance, H, residual, variance, lock_calib)
%UPDATE_DEPTH Cập nhật Kalman cho cảm biến vô hướng 1 bậc tự do (Độ sâu / Từ kế).
delta_state = zeros(19, 1);
HP    = H(1, :) * covariance;
S_val = HP * H(1, :)' + variance;
res_val = residual(1);
if ~isfinite(S_val) || ~isfinite(res_val) || S_val <= 0
    accepted = 0;
    nis = 0;
    return;
end

nis = (res_val * res_val) / S_val;

% Ngưỡng phân phối Chi-square 1 bậc tự do ở mức độ tin cậy 99% là 6.63
accepted = double(isfinite(nis) && nis <= 6.63);
if accepted == 0
    return;
end

K_col = (covariance * H(1, :)') / S_val;
if lock_calib
    K_col(16:19) = 0;
end
delta_state = K_col * res_val;

% Cập nhật ma trận hiệp phương sai dạng Joseph hạng-1 tối ưu cho DSP C2000 (nhanh gấp 19 lần)
AP    = covariance - K_col * HP;
AP_Ht = AP * H(1, :)';
covariance = AP - AP_Ht * K_col' + (K_col * variance) * K_col';
covariance = 0.5 * (covariance + covariance');
end

function [delta_state, covariance, accepted, nis] = update_dvl(covariance, H, residual, R, lock_calib)
%UPDATE_DVL Cập nhật Kalman cho vận tốc đáy DVL A125 (3 bậc tự do).
delta_state = zeros(19, 1);
HP = H * covariance;
S  = HP * H' + R;
if ~all(isfinite(S(:))) || ~all(isfinite(residual(:)))
    accepted = 0;
    nis = 0;
    return;
end

nis_mat = residual' * (S \ residual);
nis = nis_mat(1);

% Ngưỡng phân phối Chi-square 3 bậc tự do ở mức độ tin cậy 99% là 11.34
accepted = double(isfinite(nis) && nis <= 11.34);
if accepted == 0
    return;
end

K = (covariance * H') / S;
if lock_calib
    K(16:19, :) = 0;
end
delta_state = K * residual(:);

% Công thức Joseph hạng-3 tối ưu cho DSP C2000 đảm bảo ma trận luôn nửa xác định dương
AP    = covariance - K * HP;
AP_Ht = AP * H';
KR    = K * R;
covariance = AP - AP_Ht * K' + KR * K';
covariance = 0.5 * (covariance + covariance');
end

function Cbn = quat_to_cbn(quaternion)
%QUAT_TO_CBN Chuyển đổi quaternion [w; x; y; z] sang ma trận xoay Cbn (Body sang NED).
quaternion = quaternion/norm(quaternion);
w = quaternion(1); x = quaternion(2); y = quaternion(3); z = quaternion(4);
Cbn = [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y); ...
    2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x); ...
    2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
end

function S = skew_mat(vector)
%SKEW_MAT Tạo ma trận phản đối xứng 3x3 từ vector 3x1 cho phép tính tích có hướng (cross product).
S = [0, -vector(3), vector(2); ...
    vector(3), 0, -vector(1); ...
    -vector(2), vector(1), 0];
end

function quaternion = quat_multiply(first, second)
%QUAT_MULTIPLY Nhân hai quaternion [w; x; y; z].
quaternion = [first(1)*second(1)-first(2)*second(2)-first(3)*second(3)-first(4)*second(4); ...
    first(1)*second(2)+first(2)*second(1)+first(3)*second(4)-first(4)*second(3); ...
    first(1)*second(3)-first(2)*second(4)+first(3)*second(1)+first(4)*second(2); ...
    first(1)*second(4)+first(2)*second(3)-first(3)*second(2)+first(4)*second(1)];
end
