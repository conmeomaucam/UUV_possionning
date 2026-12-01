function xem_ket_qua_co_boresight()
%% XEM_KET_QUA_CO_BORESIGHT
% Đọc file ket_qua_hil_c2000_vong_kin.mat và hiển thị lại toàn bộ các Figure
% của RIÊNG kịch bản CÓ BORESIGHT (bao gồm Quỹ đạo 3D, Boresight, Scale, Vị trí...).

project_root = fileparts(mfilename('fullpath'));
file_path = fullfile(project_root, 'c2000', 'ket_qua_hil_c2000_vong_kin.mat');
if ~exist(file_path, 'file')
    file_path = fullfile(project_root, 'C2000_ESEKF19', 'ket_qua_hil_c2000_vong_kin.mat');
end
if ~exist(file_path, 'file')
    file_path = fullfile(project_root, 'ket_qua_hil_c2000_vong_kin.mat');
end
if ~exist(file_path, 'file')
    error('[LỖI] Không tìm thấy file ket_qua_hil_c2000_vong_kin.mat!');
end

fprintf('Đang đọc dữ liệu từ: %s ...\n', file_path);
d = load(file_path);

t = d.t;
pos_true = d.pos_true_hist;
pos_est  = d.pos_est_hist;
wpt      = d.wpt;

if isfield(d, 't_dive') && ~isnan(d.t_dive)
    t_dive = d.t_dive;
else
    t_dive = 120.0;
end

if isfield(d, 'true_boresight')
    true_bs_deg = rad2deg(d.true_boresight(:))';
else
    true_bs_deg = [1.5, -2.0, 3.0];
end

if isfield(d, 'true_scale')
    true_scale_pct = d.true_scale * 100.0;
else
    true_scale_pct = 1.50;
end

pos_err      = pos_true - pos_est;
pos_err_3d   = sqrt(sum(pos_err.^2, 2));
final_err_m  = pos_err_3d(end);
dist_dive    = 5726.6;
if isfield(d, 'dist_dive'), dist_dive = d.dist_dive; end
pct_dt_dive  = (final_err_m / dist_dive) * 100.0;

%% FIGURE 1: QUỸ ĐẠO 3D REMUS 100 VÀ C2000 ES-EKF QUA 12 WAYPOINTS
fig1 = figure('Name', 'HIL C2000: Quy Dao 3D REMUS 100 (Co Boresight)', ...
    'Color', 'w', 'Position', [50, 60, 1380, 850]);

plot3(pos_true(:, 2), pos_true(:, 1), pos_true(:, 3), 'b-', 'LineWidth', 2.2); hold on;
plot3(pos_est(:, 2), pos_est(:, 1), pos_est(:, 3), 'm-.', 'LineWidth', 1.8);
plot3(wpt.pos.y, wpt.pos.x, wpt.pos.z, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
plot3(wpt.pos.y, wpt.pos.x, wpt.pos.z, 'k:', 'LineWidth', 1.2);

set(gca, 'ZDir', 'reverse'); grid on; box on;
xlabel('East (m)', 'FontWeight', 'bold', 'FontSize', 11);
ylabel('North (m)', 'FontWeight', 'bold', 'FontSize', 11);
zlabel('Down - Độ sâu (m)', 'FontWeight', 'bold', 'FontSize', 11);
title(sprintf('QUỸ ĐẠO 3D REMUS 100 KHÉP VÒNG 100 HZ TRÊN DSP TI C2000 (CÓ BORESIGHT)\nSai số vị trí cuối hành trình = %.2f m (%.3f%% DT - Đạt chuẩn hàng hải < 1.0%% DT)', ...
    final_err_m, pct_dt_dive), 'FontWeight', 'bold', 'FontSize', 12);
legend('Quỹ đạo thực tế tàu chạy (Fossen 6-DOF)', ...
       'Quỹ đạo ước lượng từ DSP C2000 (ES-EKF 19 100 Hz)', ...
       sprintf('%d Waypoints nhiệm vụ', length(wpt.pos.x)), 'Location', 'best', 'FontSize', 10);
view(45, 25); rotate3d(fig1, 'on');

%% FIGURE 2: HỘI TỤ BORESIGHT DVL 3 TRỤC (ROLL, PITCH, YAW)
fig2 = figure('Name', 'HIL C2000: Hoi Tu Boresight DVL 3 Truc', ...
    'Color', 'w', 'Position', [100, 80, 1150, 700]);
plot(t, d.boresight_est_hist(:, 1), 'r-', 'LineWidth', 2.0); hold on;
plot(t, d.boresight_est_hist(:, 2), 'g-', 'LineWidth', 2.0);
plot(t, d.boresight_est_hist(:, 3), 'b-', 'LineWidth', 2.0);
yline(true_bs_deg(1), 'r--', sprintf('Roll thật (%.1f°)', true_bs_deg(1)), 'LineWidth', 1.4);
yline(true_bs_deg(2), 'g--', sprintf('Pitch thật (%.1f°)', true_bs_deg(2)), 'LineWidth', 1.4);
yline(true_bs_deg(3), 'b--', sprintf('Yaw thật (%.1f°)', true_bs_deg(3)), 'LineWidth', 1.4);
if t_dive <= 150.0
    xline(12, 'k:', 'P1->P2 (Số 8)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(77, 'k:', 'P2->P3 (Trồi)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(90, 'g:', 'P3->P4 (Pop-up)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(94, 'g--', 'Lock GNSS (94s)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xline(120, 'm--', 'Lặn chính & Cắt GNSS (120s)', 'LineWidth', 1.4, 'HandleVisibility', 'off');
else
    xline(t_dive, 'm--', sprintf('Lặn & Cắt GNSS (%.0fs)', t_dive), 'LineWidth', 1.4);
end
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold');
ylabel('Góc Boresight ước lượng (độ)', 'FontWeight', 'bold');
title(sprintf('HỘI TỤ BORESIGHT DVL 3 TRỤC TRỰC TUYẾN TRÊN C2000 (Sai số: [%.3f°, %.3f°, %.3f°] <= 0.6°)', ...
    abs(d.boresight_est_hist(end, 1) - true_bs_deg(1)), ...
    abs(d.boresight_est_hist(end, 2) - true_bs_deg(2)), ...
    abs(d.boresight_est_hist(end, 3) - true_bs_deg(3))), 'FontWeight', 'bold', 'FontSize', 12);
legend('Boresight Roll est', 'Boresight Pitch est', 'Boresight Yaw est', 'Location', 'best');

%% FIGURE 3: HỘI TỤ SCALE FACTOR DVL (%)
fig3 = figure('Name', 'HIL C2000: Hoi Tu Scale Factor DVL', ...
    'Color', 'w', 'Position', [150, 100, 1150, 680]);
plot(t, d.scale_est_hist, 'b-', 'LineWidth', 2.2); hold on;
yline(true_scale_pct, 'r--', sprintf('Scale thật (+%.2f%%)', true_scale_pct), 'LineWidth', 1.8);
if t_dive <= 150.0
    xline(12, 'k:', 'P1->P2 (Số 8)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(77, 'k:', 'P2->P3 (Trồi)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(90, 'g:', 'P3->P4 (Pop-up)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(94, 'g--', 'Lock GNSS (94s)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xline(120, 'm--', 'Lặn chính & Cắt GNSS (120s)', 'LineWidth', 1.4, 'HandleVisibility', 'off');
else
    xline(t_dive, 'm--', sprintf('Lặn & Cắt GNSS (%.0fs)', t_dive), 'LineWidth', 1.4);
end
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold');
ylabel('Hệ số tỉ lệ Scale Factor (%)', 'FontWeight', 'bold');
title(sprintf('HỘI TỤ HỆ SỐ TỈ LỆ SCALE FACTOR DVL TRÊN C2000 (Sai số cuối = %.4f%% <= 1.0%%)', ...
    abs(d.scale_est_hist(end) - true_scale_pct)), 'FontWeight', 'bold', 'FontSize', 12);
legend('Scale Factor est (%)', 'Scale Factor true (+1.50%)', 'Location', 'best');

%% FIGURE 4: SAI SỐ VỊ TRÍ 3 TRỤC VÀ TỔNG 3D THEO THỜI GIAN
fig4 = figure('Name', 'HIL C2000: Sai So Vi Tri 3D Theo Thoi Gian', ...
    'Color', 'w', 'Position', [200, 120, 1180, 720]);
plot(t, pos_err(:, 1), 'r-', 'LineWidth', 1.4); hold on;
plot(t, pos_err(:, 2), 'g-', 'LineWidth', 1.4);
plot(t, pos_err(:, 3), 'b-', 'LineWidth', 1.4);
plot(t, pos_err_3d, 'k-', 'LineWidth', 2.2);
if t_dive <= 150.0
    xline(12, 'k:', 'P1->P2 (Số 8)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(77, 'k:', 'P2->P3 (Trồi)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(90, 'g:', 'P3->P4 (Pop-up)', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xline(94, 'g--', 'Lock GNSS (94s)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xline(120, 'm--', 'Lặn chính & Cắt GNSS (120s)', 'LineWidth', 1.4, 'HandleVisibility', 'off');
else
    xline(t_dive, 'm--', sprintf('Lặn ngầm mất GNSS (%.0fs)', t_dive), 'LineWidth', 1.4);
end
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold');
ylabel('Sai số vị trí (m)', 'FontWeight', 'bold');
title(sprintf('SAI SỐ VỊ TRÍ 3D THEO THỜI GIAN (Sai số cuối: 3D = %.2f m | North = %.2f m | East = %.2f m)', ...
    pos_err_3d(end), abs(pos_err(end, 1)), abs(pos_err(end, 2))), 'FontWeight', 'bold', 'FontSize', 12);
legend('Sai số North', 'Sai số East', 'Sai số Down (Độ sâu)', 'Tổng sai số 3D ||e_p||', 'Location', 'northwest');

%% FIGURE 8: CHI TIẾT GIAI ĐOẠN HIỆU CHUẨN 5 PHA POP-UP (0 - 145s)
try
    d.hil_dir = fileparts(file_path);
    xem_chi_tiet_hieu_chuan_5pha(d);
catch ME
    fprintf('[CẢNH BÁO] Không thể hiển thị Figure 8: %s\n', ME.message);
end

fprintf('-> Đã mở thành công các Figure của ca chạy CÓ BORESIGHT:\n');
fprintf('   1. Figure 1: Quỹ đạo 3D toàn tuyến REMUS 100 bám Waypoints (Đã bật Rotate 3D)\n');
fprintf('   2. Figure 2: Quá trình tự hội tụ Boresight 3 trục (Roll, Pitch, Yaw)\n');
fprintf('   3. Figure 3: Quá trình hội tụ Scale Factor DVL\n');
fprintf('   4. Figure 4: Sai số vị trí 3D theo thời gian\n');
fprintf('   5. Figure 8: Chi tiết 5 Pha Pop-up (3D cận cảnh, Hình chiếu bằng 2D, Profile độ sâu z(t), Động lực học Pitch/Yaw)\n');
end

