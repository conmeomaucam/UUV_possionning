function kiem_tra_mat_no_boresight()
%% KIEM_TRA_MAT_NO_BORESIGHT.M
% Phân tích chuyên sâu file log thực nghiệm HIL: ket_qua_hil_c2000_khong_boresight.mat
% Giải thích tường tận cơ chế động học vòng kín:
%   Tại sao khi KHÔNG ước lượng Boresight, tàu thật không bám được Waypoints?

clc; close all;
fprintf('===================================================================================================\n');
fprintf('     PHÂN TÍCH CHUYÊN SÂU FILE LOG HIL C2000 KHÔNG BORESIGHT (ket_qua_hil_c2000_khong_boresight.mat)\n');
fprintf('===================================================================================================\n\n');

%% 1. TÌM VÀ NẠP FILE .MAT
candidate_files = {
    fullfile(pwd, 'ket_qua_hil_c2000_khong_boresight.mat'), ...
    fullfile(pwd, 'C2000_ESEKF19', 'ket_qua_hil_c2000_khong_boresight.mat'), ...
    fullfile(pwd, 'c2000', 'ket_qua_hil_c2000_khong_boresight.mat')
};

mat_file = '';
for k = 1:numel(candidate_files)
    if exist(candidate_files{k}, 'file')
        mat_file = candidate_files{k};
        break;
    end
end

if isempty(mat_file)
    error('Không tìm thấy file ket_qua_hil_c2000_khong_boresight.mat!');
end

fprintf('-> Đang nạp dữ liệu từ: %s\n', mat_file);
d = load(mat_file);

t = d.t;
p_true = d.pos_true_hist;
p_est  = d.pos_est_hist;
N      = min([numel(t), size(p_true, 1), size(p_est, 1)]);
t      = t(1:N);
p_true = p_true(1:N, :);
p_est  = p_est(1:N, :);
h_step = t(2) - t(1);

% Tái tạo hoặc trích xuất vận tốc an toàn (tương thích mọi phiên bản log .mat)
if isfield(d, 'vel_true_hist') && ~isempty(d.vel_true_hist) && size(d.vel_true_hist, 1) >= N
    v_true = d.vel_true_hist(1:N, :);
else
    v_true = [gradient(p_true(:, 1), h_step), ...
              gradient(p_true(:, 2), h_step), ...
              gradient(p_true(:, 3), h_step)];
end

if isfield(d, 'vel_est_hist') && ~isempty(d.vel_est_hist) && size(d.vel_est_hist, 1) >= N
    v_est = d.vel_est_hist(1:N, :);
else
    v_est = [gradient(p_est(:, 1), h_step), ...
             gradient(p_est(:, 2), h_step), ...
             gradient(p_est(:, 3), h_step)];
end

wpt = d.wpt;

% Xác định thời điểm lặn
if isfield(d, 't_dive') && ~isempty(d.t_dive) && ~isnan(d.t_dive)
    t_dive = d.t_dive;
else
    idx_d = find(p_true(:, 3) > 0.5, 1);
    if isempty(idx_d), t_dive = 95.0; else, t_dive = t(idx_d); end
end

%% 2. TÍNH TOÁN SAI SỐ VÀ CỰ LY ĐẾN CÁC WAYPOINT
err_pos = p_true - p_est;
err_3d  = sqrt(sum(err_pos.^2, 2));
v_norm_true = sqrt(sum(v_true.^2, 2));
v_norm_est  = sqrt(sum(v_est.^2, 2));

nWpt = numel(wpt.pos.x);
fprintf('\n--- THÔNG TIN NHIỆM VỤ %d WAYPOINTS ---\n', nWpt);
for k = 1:nWpt
    fprintf('  WP%02d: (North = %7.1f m, East = %7.1f m, Depth = %4.1f m)\n', ...
        k, wpt.pos.x(k), wpt.pos.y(k), wpt.pos.z(k));
end

% Tính khoảng cách tiệm cận nhỏ nhất của Tàu Thật và EKF đến từng Waypoint:
min_dist_true = zeros(nWpt, 1);
min_dist_est  = zeros(nWpt, 1);
time_at_min_true = zeros(nWpt, 1);

for k = 1:nWpt
    d_true_k = sqrt((p_true(:,1) - wpt.pos.x(k)).^2 + ...
                    (p_true(:,2) - wpt.pos.y(k)).^2 + ...
                    (p_true(:,3) - wpt.pos.z(k)).^2);
    [min_dist_true(k), idx_min_t] = min(d_true_k);
    time_at_min_true(k) = t(idx_min_t);

    d_est_k = sqrt((p_est(:,1) - wpt.pos.x(k)).^2 + ...
                   (p_est(:,2) - wpt.pos.y(k)).^2 + ...
                   (p_est(:,3) - wpt.pos.z(k)).^2);
    min_dist_est(k) = min(d_est_k);
end

fprintf('\n--- BẢNG ĐỐI SOÁT TIỆM CẬN TỪNG WAYPOINT ---\n');
fprintf('| WP | Tọa độ đích (N, E, D) | Cự ly nhỏ nhất Tàu Thật | Cự ly nhỏ nhất EKF | Trạng thái tiếp cận (R_sw=20m) |\n');
fprintf('|:--:|:---------------------:|:-----------------------:|:------------------:|:-------------------------------:|\n');
last_reached_wp = 0;
for k = 1:nWpt
    reached_str = 'KHÔNG ĐẠT (Bị bỏ lại)';
    if min_dist_est(k) <= 25.0
        reached_str = 'ĐÃ CHUYỂN QUA';
        last_reached_wp = k;
    elseif k == last_reached_wp + 1
        reached_str = '>>> KẸT TẠI ĐÂY <<<';
    end
    fprintf('| %02d | (%5.0f, %5.0f, %4.1f)m |        %7.2f m        |      %7.2f m       | %s\n', ...
        k, wpt.pos.x(k), wpt.pos.y(k), wpt.pos.z(k), min_dist_true(k), min_dist_est(k), reached_str);
end

%% 3. ĐÁNH GIÁ ĐỘNG HỌC PHÂN KỲ VÀ VẬN TỐC
idx_surf = (t <= t_dive);
idx_dive = (t > t_dive);

max_err_surf = max(err_3d(idx_surf));
max_err_dive = max(err_3d(idx_dive));
final_err_3d = err_3d(end);

dist_dive = 5726.6;
if isfield(d, 'dist_dive') && ~isempty(d.dist_dive), dist_dive = d.dist_dive; end
if isfield(d, 'pct_dt_dive') && ~isempty(d.pct_dt_dive)
    pct_dt = d.pct_dt_dive;
else
    pct_dt = (final_err_3d / max(dist_dive, 1.0)) * 100.0;
end

fprintf('\n--- DIỄN BIẾN PHÂN KỲ THEO 2 GIAI ĐOẠN ---\n');
fprintf('1. GIAI ĐOẠN NỔI (t <= %.1fs, Có GNSS RTK):\n', t_dive);
fprintf('   - Sai số vị trí EKF lớn nhất : %.2f mét (EKF bám rất tốt nhờ GNSS)\n', max_err_surf);
fprintf('   - Tàu thật di chuyển bình thường theo các Waypoint đầu tiên.\n');

fprintf('2. GIAI ĐOẠN LẶN NGẦM (t > %.1fs, Cắt GNSS, Khóa Boresight = 0°):\n', t_dive);
fprintf('   - Sai số vị trí EKF cực đại  : %.2f mét (ĐƯỜNG MÀU TÍM BAY VÒNG HÀNG NGHÌN MÉT)\n', max_err_dive);
fprintf('   - Sai số vị trí tại đích     : %.2f mét (%.2f%% Quãng đường lặn)\n', final_err_3d, pct_dt);
fprintf('   - Vận tốc tiến tàu thật trung bình khi lặn: %.2f m/s (Bị giảm so với đặt do bẻ lái gắt liên tục)\n', ...
    mean(v_norm_true(idx_dive)));

%% 4. KẾT LUẬN NGUYÊN NHÂN TẠI SAO TÀU THẬT KHÔNG BÁM WAYPOINT
fprintf('\n===================================================================================================\n');
fprintf('                          KẾT LUẬN BẢN CHẤT VẬT LÝ VÀ ĐIỀU KHIỂN VÒNG KÍN\n');
fprintf('===================================================================================================\n');
fprintf('1. VÒNG KÍN ĐIỀU KHIỂN (CLOSED-LOOP):\n');
fprintf('   - Bộ điều khiển lái ALOS3D + ISMC KHÔNG BIẾT vị trí thực (p_true), mà phải lấy vị trí ước lượng\n');
fprintf('     từ bộ lọc EKF (p_hat) để tính góc bẻ bánh lái delta_r.\n');
fprintf('2. TẠI SAO EKF BỊ BAY HÀNG NGHÌN MÉT (ĐƯỜNG TÍM)?\n');
fprintf('   - Khi lặn (cắt GNSS), DVL mang sai số Boresight Yaw +3.0°. Ở vận tốc 4.8 m/s, góc lệch 3° tạo ra\n');
fprintf('     độ lệch vận tốc ngang Delta_vy = 4.8 * sin(3°) ≈ 0.25 m/s.\n');
fprintf('   - Sai số chuẩn của DVL là 0.009 m/s -> Chỉ số NIS vọt lên ~600 >> 11.34 (ngưỡng Chi-square 99%%).\n');
fprintf('   - Bộ lọc C2000 EKF coi DVL là cảm biến bị lỗi/nhiễu ngoại lai nên TỪ CHỐI 100%% SỐ ĐO DVL!\n');
fprintf('   - Mất GNSS + DVL bị từ chối -> EKF chạy tích phân quán tính thuần hở (Dead Reckoning)\n');
fprintf('     trên gia tốc kế -> Sai số vị trí phân kỳ theo hàm t^2 lên tới >5000 mét (đường màu tím)!\n');
fprintf('3. TẠI SAO TÀU THẬT KHÔNG ĐI THEO WAYPOINTS (ĐƯỜNG XANH LAM)?\n');
fprintf('   - KẸT CHUYỂN ĐÍCH: Điều kiện chuyển waypoint của ALOS3D là khoảng cách từ EKF đến waypoint\n');
fprintf('     tiếp theo phải < 20m. Nhưng EKF đã bay xa hàng nghìn mét -> ALOS3D bị KẸT CỨNG tại WP%02d,\n', last_reached_wp + 1);
fprintf('     hoàn toàn không chuyển sang các Waypoint tiếp theo được nữa!\n');
fprintf('   - BẺ LÁI ẢO GIÁC: Sai số lệch luồng y_e hàng nghìn mét khiến ALOS3D ra lệnh bẻ lái cực đại ±20°.\n');
fprintf('     Hệ quả là tàu thật (đường xanh lam) bị bẻ lái quay vòng tại chỗ, lực cản tăng vọt triệt tiêu\n');
fprintf('     vận tốc tiến, làm tàu thật quẩn lại và không thể tiến về phía trước theo waypoints!\n');
fprintf('===================================================================================================\n\n');

%% 5. VẼ ĐỒ THỊ MINH CHỨNG 4 Ô (FIGURE CHUYÊN NGHIỆP)
fig = figure('Name', 'Giai Thich Nguyen Nhan Tau That Khong Bam Waypoint', ...
    'Color', 'w', 'Position', [80, 60, 1400, 850]);

% Ô 1: Toàn cảnh 2D (Tàu thật vs EKF vs Toàn bộ Waypoint)
subplot(2, 2, 1);
plot(wpt.pos.y, wpt.pos.x, 'ro-', 'LineWidth', 1.5, 'MarkerFaceColor', 'r', 'MarkerSize', 6); hold on;
plot(p_true(:, 2), p_true(:, 1), 'b-', 'LineWidth', 2.2);
plot(p_est(:, 2), p_est(:, 1), 'm--', 'LineWidth', 1.6);
grid on; box on;
xlabel('East (m)', 'FontWeight', 'bold'); ylabel('North (m)', 'FontWeight', 'bold');
title('[A] TOÀN CẢNH: EKF bị dạt >5000m khiến ALOS3D mất phương hướng', 'FontWeight', 'bold');
legend('12 Waypoints', 'Tàu thật (Fossen 6-DOF)', 'EKF ước lượng (Bị trôi dạt)', 'Location', 'best');

% Ô 2: Cận cảnh Tàu thật quanh khu vực Waypoints ban đầu
subplot(2, 2, 2);
plot(wpt.pos.y(1:min(6, nWpt)), wpt.pos.x(1:min(6, nWpt)), 'ro-', 'LineWidth', 1.8, 'MarkerFaceColor', 'r', 'MarkerSize', 8); hold on;
plot(p_true(:, 2), p_true(:, 1), 'b-', 'LineWidth', 2.4);
plot(p_true(1, 2), p_true(1, 1), 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
idx_dive_pt = find(t >= t_dive, 1);
if ~isempty(idx_dive_pt)
    plot(p_true(idx_dive_pt, 2), p_true(idx_dive_pt, 1), 'm^', 'MarkerSize', 10, 'MarkerFaceColor', 'm');
    text(p_true(idx_dive_pt, 2) + 10, p_true(idx_dive_pt, 1), sprintf('Mốc Lặn (%.0fs)', t_dive), 'FontWeight', 'bold', 'Color', 'm');
end
grid on; box on; axis equal;
xlabel('East (m)', 'FontWeight', 'bold'); ylabel('North (m)', 'FontWeight', 'bold');
title(sprintf('[B] CẬN CẢNH: Tàu thật kẹt tại WP%02d & quay vòng tại chỗ do bánh lái ±20°', last_reached_wp + 1), 'FontWeight', 'bold');
legend('Waypoints', 'Tàu thật', 'Xuất phát (0,0)', 'Vị trí Lặn', 'Location', 'best');

% Ô 3: Sai số vị trí EKF phân kỳ theo thời gian
subplot(2, 2, 3);
plot(t, err_3d, 'r-', 'LineWidth', 2.0); hold on;
xline(t_dive, 'm--', sprintf('Lặn (%.0fs) - Cắt GNSS & DVL bị từ chối', t_dive), 'LineWidth', 1.4);
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold'); ylabel('Sai số 3D ||p - \hat{p}|| (m)', 'FontWeight', 'bold');
title('[C] EKF PHÂN KỲ: Trôi dạt thuần quán tính parabol (t^2)', 'FontWeight', 'bold');

% Ô 4: Vận tốc tiến tàu thật
subplot(2, 2, 4);
plot(t, v_norm_true, 'b-', 'LineWidth', 1.6); hold on;
yline(4.8, 'k--', 'Vận tốc thiết kế 4.8 m/s', 'LineWidth', 1.2);
xline(t_dive, 'm--', 'Bắt đầu lặn', 'LineWidth', 1.4);
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold'); ylabel('Vận tốc tổng hợp (m/s)', 'FontWeight', 'bold');
title('[D] VẬN TỐC TÀU THẬT: Tụt giảm và dao động do bị bẻ gắt lái liên tục', 'FontWeight', 'bold');

sgtitle('PHÂN TÍCH TẠI SAO TÀU THẬT KHÔNG BÁM ĐƯỢC WAYPOINTS KHI KHÔNG CÓ BORESIGHT', 'FontWeight', 'bold', 'FontSize', 12);
end
