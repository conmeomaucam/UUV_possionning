function ve_quy_dao_5_pha_popup()
%% VE_QUY_DAO_5_PHA_POPUP
% Script trực quan hóa chi tiết cấu trúc hình học và các pha cơ động
% của Quỹ đạo Pop-up Calibration & Tuần tra sâu đúng 5000.00 m:
%   - Pha 1: Calib Boresight Chữ S trên mặt nước (0 -> 95s, z = 0.0m, v = 4.8 m/s, GNSS RTK 100%)
%   - Pha 2: Quỹ đạo Calib Từ Kế 2 Cái Búa NỚI RỘNG ở z = 6.0m phẳng lì (95 -> 620s, d=60m, stem=45m)
%   - Pha 3: Lặn ngầm tuần tra sâu đúng 5000.00 m (t >= 620s -> ~2350s < 3500s Timeout, đích nổi z=0m)

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, 'MISSION_PLANNER'));

[wpt, info] = tao_quy_dao_5_pha_popup('d_hammer', 60.0, 'w_stem', 45.0, 'z_mag', 6.0, 'v_mag', 2.4, 'v_boresight', 4.8, 'include_deep_mission', true);

phase_id = info.phase_id;
wx = wpt.pos.x;
wy = wpt.pos.y;
wz = wpt.pos.z;
ws = wpt.speed;

% Bảng màu cho từng Pha
colors = [
    0.85, 0.35, 0.10;  % Pha 1: Cam đỏ (Cơ động Boresight Chữ S 4.8 m/s mặt nước z=0m)
    0.10, 0.70, 0.25;  % Pha 2: Xanh lá cây (2 Cái Búa z=6m phẳng lì nới rộng)
    0.20, 0.50, 0.85   % Pha 3: Xanh dương đậm (Tuần tra sâu đúng 5000.00 m)
];
phase_names = {
    'P1: Boresight Chữ S (0-95s, z=0m, v=4.8m/s, GNSS RTK 100%)', ...
    'P2: Calib Từ Kế 2 Cái Búa (95-620s, z=6m cố định, d=60m, stem=45m)', ...
    'P3: Tuần tra sâu đúng 5000.00m (t\ge620s, đích nổi z=0m)'
};

%% FIGURE 1: CHI TIẾT VÙNG HIỆU CHUẨN (3D VÀ CÁC HÌNH CHIẾU)
fig1 = figure('Name', 'Chi Tiet Quy Dao Calib (Boresight Chu S + 2 Cai Bua Tu Ke)', ...
    'Color', 'w', 'Position', [60, 60, 1400, 850]);

% Subplot 1: 3D View của vùng hiệu chuẩn (Pha 1 & Pha 2)
subplot(2, 2, [1, 3]);
idx_cal = (phase_id <= 2);
plot3(wy(idx_cal), wx(idx_cal), wz(idx_cal), 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off'); hold on;
for p = 1:2
    m = (phase_id == p);
    if any(m)
        plot3(wy(m), wx(m), wz(m), 'o-', 'Color', colors(p, :), 'LineWidth', 2.2, ...
            'MarkerSize', 6, 'MarkerFaceColor', colors(p, :), 'DisplayName', phase_names{p});
    end
end
grid on; box on; set(gca, 'ZDir', 'reverse', 'FontSize', 10);
xlabel('East y (m)', 'FontWeight', 'bold');
ylabel('North x (m)', 'FontWeight', 'bold');
zlabel('Depth z (m)', 'FontWeight', 'bold');
title('KHÔNG GIAN 3D: VÙNG CALIB (P1 BORESIGHT CHỮ S z=0m & P2 HAI CÁI BÚA z=6m)', 'FontSize', 12, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.5);
view(38, 28);
rotate3d on;

% Subplot 2: Mặt phẳng ngang 2D (East vs North)
subplot(2, 2, 2);
plot(wy(idx_cal), wx(idx_cal), 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off'); hold on;
for p = 1:2
    m = (phase_id == p);
    if any(m)
        plot(wy(m), wx(m), 'o-', 'Color', colors(p, :), 'LineWidth', 2.0, ...
            'MarkerSize', 5, 'MarkerFaceColor', colors(p, :), 'HandleVisibility', 'off');
    end
end
grid on; box on; axis equal; set(gca, 'FontSize', 10);
xlabel('East y (m)', 'FontWeight', 'bold');
ylabel('North x (m)', 'FontWeight', 'bold');
title('MẶT BẰNG 2D: P1 BORESIGHT CHỮ S (z=0m) & P2 HAI CÁI BÚA TỪ KẾ (z=6m)', 'FontSize', 11, 'FontWeight', 'bold');

% Subplot 3: Profile Độ sâu dọc theo hành trình East (y)
subplot(2, 2, 4);
for p = 1:2
    m = (phase_id == p);
    if any(m)
        plot(wy(m), wz(m), 's-', 'Color', colors(p, :), 'LineWidth', 2.0, ...
            'MarkerSize', 6, 'MarkerFaceColor', colors(p, :), 'HandleVisibility', 'off'); hold on;
    end
end
grid on; box on; set(gca, 'YDir', 'reverse', 'FontSize', 10);
xlabel('East y (m)', 'FontWeight', 'bold');
ylabel('Độ sâu z (m)', 'FontWeight', 'bold');
title('PROFILE ĐỘ SÂU (P1 MẶT NƯỚC z=0m BORESIGHT -> P2 z=6m CALIB TỪ KẾ)', 'FontSize', 11, 'FontWeight', 'bold');
yline(0, 'g--', 'Mặt nước z=0 (GNSS RTK + Boresight)', 'LineWidth', 1.2, 'FontSize', 9);
yline(6, 'b:', 'Độ sâu cố định z=6m (Calib Từ kế)', 'LineWidth', 1.0, 'FontSize', 9);

%% FIGURE 2: TOÀN BỘ QUỸ ĐẠO HÀNH TRÌNH (BAO GỒM TUẦN TRA SÂU 5.0 KM)
fig2 = figure('Name', 'Toan Bo Hanh Trinh REMUS 100 (Boresight + Calib Tu Ke + Tuan Tra Sau 5.0 km)', ...
    'Color', 'w', 'Position', [100, 100, 1300, 800]);

plot3(wy, wx, wz, 'b-', 'LineWidth', 1.8); hold on;
plot3(wy, wx, wz, 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
for p = 1:3
    m = (phase_id == p);
    if any(m)
        plot3(wy(m), wx(m), wz(m), 'o-', 'Color', colors(p, :), 'LineWidth', 2.2, ...
            'MarkerSize', 6, 'MarkerFaceColor', colors(p, :), 'DisplayName', phase_names{p});
    end
end
grid on; box on; set(gca, 'ZDir', 'reverse', 'FontSize', 10);
xlabel('East y (m)', 'FontWeight', 'bold');
ylabel('North x (m)', 'FontWeight', 'bold');
zlabel('Depth z (m)', 'FontWeight', 'bold');
title(sprintf('TOÀN BỘ QUỸ ĐẠO HÀNH TRÌNH: %d Waypoints (Tổng cự ly: %.2f km, Chặng lặn sâu đúng %.2f km)', ...
    length(wx), info.total_dist_est / 1000, info.dist_deep_m / 1000), 'FontSize', 12, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 9);
view(35, 24);
rotate3d on;

end
