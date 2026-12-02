function [align_state, is_done, state_init, P_init, Q_init] = esekf19_align( ...
    align_state, imu_meas, mag_meas, gnss_meas, depth_meas, flags, cfg, noise_cfg)
%ESEKF19_ALIGN Thuật toán căn chỉnh tĩnh ban đầu (Initial Alignment) cho hệ dẫn đường UUV
%   Thực hiện tuần tự 2 pha căn chỉnh chuẩn theo vật lý và cảm biến:
%     - Pha 1: Căn chỉnh thô góc nghiêng (Leveling) bằng gia tốc kế (mặc định 2 giây = 200 mẫu ở 100 Hz).
%     - Pha 2: Căn chỉnh thô góc hướng (Heading Alignment) bằng từ kế bù nghiêng hoặc GNSS (5 mẫu ở 5 Hz).
%     - Pha 3 (Hoàn thành): Tự động tính Euler ban đầu, gọi esekf19_init để sinh state (20x1),
%       hiệp phương sai P (19x19) và Q (19x19) tương thích hoàn toàn cho esekf19_step.
%
%   Cú pháp:
%       [align_state, is_done, state_init, P_init, Q_init] = esekf19_align( ...
%           align_state, imu_meas, mag_meas, gnss_meas, depth_meas, flags, cfg, noise_cfg)
%
%   Đầu vào:
%       align_state - Vector trạng thái nội bộ của bộ căn chỉnh (11x1):
%                     (1) phase: Pha hiện tại (1: Leveling, 2: Heading, 3: Đã xong)
%                     (2) level_count: Số mẫu gia tốc kế đã tích lũy
%                     (3) Pha 1: trạng thái kiểm tra chuyển động GNSS; pha 2: số mẫu hướng
%                     (4) roll0: Góc roll ước lượng sau leveling (rad)
%                     (5) pitch0: Góc pitch ước lượng sau leveling (rad)
%                     (6) psi0: Góc yaw ước lượng sau heading align (rad)
%                     (7:8) Pha 1: vận tốc GNSS Bắc, Đông ban đầu; pha 2: tổng sin, cos góc hướng
%                     (9:11) Pha 1: tổng gia tốc kế; pha 2: (9) bằng 1 nếu đã xác nhận ổn định
%       imu_meas    - Vector đo thô IMU 6x1: [accel_meas(3); gyro_meas(3)] (m/s^2, rad/s)
%       mag_meas    - Vector từ trường 3 trục trong hệ thân [mx; my; mz] (3x1)
%       gnss_meas   - Vector đo GNSS [pos_NED(3); vel_NED(3); yaw(1)] (7x1)
%       depth_meas  - Giá trị đo độ sâu từ cảm biến áp suất (m)
%       flags       - Cờ hợp lệ cảm biến [co_GNSS; co_Depth; co_DVL; co_MAG] (4x1)
%       cfg         - Vector cấu hình bộ lọc ES-EKF (23x1)
%       noise_cfg   - Vector tham số nhiễu quá trình (8x1)
%
%   Đầu ra:
%       align_state - Vector trạng thái căn chỉnh cập nhật (11x1)
%       is_done     - Cờ báo hoàn thành (true/false)
%       state_init  - Vector trạng thái danh định ban đầu (20x1) khi is_done == true
%       P_init      - Ma trận hiệp phương sai ban đầu (19x19) khi is_done == true
%       Q_init      - Ma trận hiệp phương sai nhiễu quá trình (19x19) khi is_done == true

% 1. Khởi tạo mặc định nếu align_state rỗng
if isempty(align_state) || numel(align_state) < 11
    % [phase; level_count; head_count; roll0; pitch0; psi0; head_sin; head_cos; ax_sum; ay_sum; az_sum]
    align_state = [1; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0];
end

phase       = align_state(1);
level_count = align_state(2);
head_count  = align_state(3);
roll0       = align_state(4);
pitch0      = align_state(5);
psi0        = align_state(6);
head_sin    = align_state(7);
head_cos    = align_state(8);

is_done    = false;
state_init = zeros(20, 1);
P_init     = zeros(19, 19);
Q_init     = zeros(19, 19);

% Nếu đã hoàn thành từ trước, trả về ngay
if phase >= 3
    is_done = true;
    return;
end

h = cfg(1);
gravity = cfg(2);
N_level = round(2.0 / h); % 2 giây tích lũy gia tốc kế (200 mẫu ở 100 Hz)
N_head  = 5;              % 5 mẫu đo hướng (1 giây ở 5 Hz)

accel_meas = imu_meas(1:3);
sigma_static = 0.5 * pi / 180;
sigma_dynamic_pitch = 3 * pi / 180;

% =========================================================================
% PHA 1: LEVELING BẰNG GIA TỐC KẾ
% =========================================================================
if phase == 1
    accel_sum   = align_state(9:11) + accel_meas;
    level_count = level_count + 1;
    % Dùng các ô nhớ trống của pha hướng để giữ giao diện cố định 11 phần tử.
    % 0: chưa có vận tốc đầu, 1: đã có, 2: ổn định đến cuối cửa sổ, 3: đã biến động.
    motion_state = align_state(3);
    if flags(1) ~= 0 && numel(gnss_meas) >= 5 && all(isfinite(gnss_meas(4:5)))
        velocity_ne = gnss_meas(4:5);
        if motion_state == 0 && level_count <= N_level / 4
            align_state(7:8) = velocity_ne;
            motion_state = 1;
        elseif motion_state == 1 || motion_state == 2
            % Gia tốc gây sai pitch 0,5 độ trong cửa sổ căn chỉnh, cộng
            % biên nhiễu 3 sigma của hiệu hai mẫu vận tốc độc lập.
            dv_limit = gravity * tan(sigma_static) * (N_level*h) + 3*sqrt(2)*cfg(16);
            dv = velocity_ne - align_state(7:8);
            if sum(dv.^2) > dv_limit^2
                motion_state = 3;
            elseif level_count >= 3*N_level/4
                motion_state = 2;
            end
        end
    end
    align_state(2:3) = [level_count; motion_state];
    align_state(9:11) = accel_sum;

    if level_count >= N_level
        f_avg  = accel_sum / level_count;
        % Tính Roll, Pitch tĩnh từ trọng trường
        roll0  = atan2(-f_avg(2), -f_avg(3));
        pitch0 = atan2(f_avg(1), sqrt(f_avg(2)^2 + f_avg(3)^2));
        steady = motion_state == 2 && abs(sqrt(sum(f_avg.^2)) - gravity) <= gravity*tan(sigma_static);
        align_state(1) = 2;
        align_state(3:5) = [0; roll0; pitch0];
        align_state(7:11) = [0; 0; double(steady); 0; 0];
    end
    return;

% =========================================================================
% PHA 2: XÁC ĐỊNH GÓC HƯỚNG BAN ĐẦU (HEADING ALIGNMENT)
% =========================================================================
elseif phase == 2
    psi_sample = 0;
    has_psi_sample = false;

    % Góc hướng ban đầu: VectorNav VN-210-S là cảm biến đơn ăng-ten (Single-Antenna GNSS/INS),
    % KHÔNG có GNSS Heading. Thông tin hướng hoàn toàn dựa vào Từ kế 3 trục (MAG) đã bù nghiêng
    used_mag = false;
    if numel(flags) >= 4 && flags(4) ~= 0 && numel(mag_meas) == 3 && all(isfinite(mag_meas(:)))
        cr0 = cos(roll0); sr0 = sin(roll0);
        cp0 = cos(pitch0); sp0 = sin(pitch0);
        Rx0 = [1, 0, 0; 0, cr0, -sr0; 0, sr0, cr0];
        Ry0 = [cp0, 0, sp0; 0, 1, 0; -sp0, 0, cp0];
        m_level = Ry0 * Rx0 * mag_meas;
        
        declination = 0;
        if numel(cfg) >= 22
            declination = cfg(22);
        end
        if m_level(1)^2 + m_level(2)^2 > 1e-18
            psi_sample = atan2(-m_level(2), m_level(1)) + declination;
            has_psi_sample = true;
            used_mag = true;
        end
    end

    % Dự phòng: Nếu có hệ thống GNSS kép (Dual-Antenna ví dụ GEO-FOG 3D) có gnss_meas(7) hợp lệ
    if ~has_psi_sample && flags(1) ~= 0 && numel(gnss_meas) >= 7 && isfinite(gnss_meas(7)) && (abs(gnss_meas(7)) <= 10.0)
        psi_sample = gnss_meas(7);
        has_psi_sample = true;
    end

    if has_psi_sample
        % Tích lũy vector góc hướng trên đường tròn đơn vị
        head_sin   = head_sin + sin(psi_sample);
        head_cos   = head_cos + cos(psi_sample);
        head_count = head_count + 1;

        if head_count >= N_head
            psi0 = atan2(head_sin, head_cos);

            % Gọi hàm khởi tạo ma trận chuẩn của hệ thống
            [state_init, P_init, Q_init] = esekf19_init([roll0; pitch0; psi0], gravity, noise_cfg);

            % Cập nhật vị trí và vận tốc ban đầu từ GNSS / Depth nếu có sẵn
            if flags(1) ~= 0 && numel(gnss_meas) >= 6 && all(isfinite(gnss_meas(1:6)))
                state_init(1:3) = gnss_meas(1:3);
                state_init(4:6) = gnss_meas(4:6);
            end
            if flags(2) ~= 0
                state_init(3) = depth_meas;
                sigma_z0 = cfg(18);
            else
                sigma_z0 = cfg(15);
            end

            % Đồng bộ ma trận hiệp phương sai khởi tạo P_init theo cấu hình cảm biến cfg
            sigma_bs0 = 3.0 * pi / 180;
            if used_mag && numel(cfg) >= 23 && cfg(23) > 0
                sigma_psi0 = cfg(23) / sqrt(head_count);
            elseif cfg(17) > 0
                sigma_psi0 = cfg(17) / sqrt(head_count);
            else
                sigma_psi0 = 2.0 * pi / 180;
            end
            P_init(1, 1)   = cfg(15)^2;
            P_init(2, 2)   = cfg(15)^2;
            P_init(3, 3)   = sigma_z0^2;
            P_init(4, 4)   = cfg(16)^2;
            P_init(5, 5)   = cfg(16)^2;
            P_init(6, 6)   = cfg(16)^2;
            P_init(7, 7)   = sigma_static^2;
            % Trạng thái pha 2 lưu từ bản cũ còn chứa tổng gia tốc ở ô (9).
            if align_state(9) == 1 && align_state(10) == 0 && align_state(11) == 0
                P_init(8, 8) = sigma_static^2;
            else
                P_init(8, 8) = sigma_dynamic_pitch^2;
            end
            P_init(9, 9)   = sigma_psi0^2;
            P_init(10, 10) = (2.0e-3 * gravity)^2;
            P_init(11, 11) = (2.0e-3 * gravity)^2;
            P_init(12, 12) = (2.0e-3 * gravity)^2;
            P_init(13, 13) = (0.6 * pi / 180 / 3600)^2;
            P_init(14, 14) = (0.6 * pi / 180 / 3600)^2;
            P_init(15, 15) = (0.6 * pi / 180 / 3600)^2;
            P_init(16, 16) = (0.03)^2;
            P_init(17, 17) = sigma_bs0^2;
            P_init(18, 18) = sigma_bs0^2;
            P_init(19, 19) = sigma_bs0^2;

            phase   = 3; % Hoàn tất căn chỉnh!
            is_done = true;
        end
    end
end

% Cập nhật lại align_state
align_state(1:8) = [phase; level_count; head_count; roll0; pitch0; psi0; head_sin; head_cos];

end

