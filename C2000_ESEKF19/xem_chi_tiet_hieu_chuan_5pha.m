function fig = xem_chi_tiet_hieu_chuan_5pha(varargin)
%% XEM_CHI_TIET_HIEU_CHUAN_5PHA
% Hiển thị Đồ thị Chi tiết Giai đoạn Hiệu chuẩn:
%   1. Calib Từ Kế: Quỹ đạo 2 Cái Búa (2 Hammers / T-shapes) ở độ sâu cố định z = 6.0m
%      (mỗi cạnh d = 30m, cán rộng 15m, đỉnh đầu búa 2.5d = 75m, quét đủ 4 hướng la bàn 0°, 90°, 180°, 270°)
%   2. Calib Boresight DVL & Scale Factor: Nổi lên mặt nước z = 0m, cơ động chữ S (S-Turn) tốc độ cao v = 5.0 m/s
%      (lượn trái North +25m, lượn phải North -25m tạo v_sway = +/-0.8 m/s giúp Boresight Roll hội tụ <= 0.6°)
%   3. Chuyển tiếp lặn ngầm thực hiện nhiệm vụ chính 5.00 km (Timeout 2300s).

%% 1. NẠP DỮ LIỆU
if nargin > 0 && isstruct(varargin{1})
    d = varargin{1};
else
    if nargin > 0 && ischar(varargin{1}) && exist(varargin{1}, 'file')
        file_path = varargin{1};
    else
        project_root = fileparts(mfilename('fullpath'));
        candidates = {
            fullfile(project_root, 'c2000', 'ket_qua_hil_c2000_vong_kin.mat'), ...
            fullfile(project_root, 'C2000_ESEKF19', 'ket_qua_hil_c2000_vong_kin.mat'), ...
            fullfile(project_root, 'ket_qua_hil_c2000_vong_kin.mat')
        };
        file_path = '';
        for k = 1:numel(candidates)
            if exist(candidates{k}, 'file')
                file_path = candidates{k};
                break;
            end
        end
        if isempty(file_path)
            error('[LỖI] Không tìm thấy file ket_qua_hil_c2000_vong_kin.mat!');
        end
    end
    fprintf('Đang đọc dữ liệu từ: %s ...\n', file_path);
    d = load(file_path);
end

t = d.t;
pos_true = d.pos_true_hist;
pos_est  = d.pos_est_hist;
wpt      = d.wpt;

if isfield(d, 'euler_true_hist') && isfield(d, 'euler_est_hist')
    euler_true = d.euler_true_hist;
    euler_est  = d.euler_est_hist;
else
    euler_true = zeros(size(pos_true));
    euler_est  = zeros(size(pos_est));
end

%% 2. TRÍCH XUẤT DỮ LIỆU GIAI ĐOẠN HIỆU CHUẨN (t <= 700s)
t_p1   = 95.0;
t_p2   = 620.0;
t_p3   = 620.0;
t_gnss = 0.0;
t_p4   = 620.0;
t_cal_max = 680.0;

if isfield(d, 'mission_info')
    if isfield(d.mission_info, 't_phase1_end'), t_p1 = d.mission_info.t_phase1_end; end
    if isfield(d.mission_info, 't_phase2_end'), t_p2 = d.mission_info.t_phase2_end; end
    if isfield(d.mission_info, 't_main_dive'),  t_p4 = d.mission_info.t_main_dive; end
    t_cal_max = t_p4 + 40.0;
end

idx_cal = find(t <= t_cal_max);
if isempty(idx_cal)
    idx_cal = 1:min(70000, length(t));
end

t_cal = t(idx_cal);
p_true_cal = pos_true(idx_cal, :);
p_est_cal  = pos_est(idx_cal, :);

% Lọc các Waypoint hiệu chuẩn (y < 800m)
idx_wpt_cal = find(wpt.pos.y(:) < 800.0);
if isempty(idx_wpt_cal)
    idx_wpt_cal = 1:min(25, length(wpt.pos.x));
end
wx_cal = wpt.pos.x(idx_wpt_cal);
wy_cal = wpt.pos.y(idx_wpt_cal);
wz_cal = wpt.pos.z(idx_wpt_cal);

%% 3. TẠO CỬA SỔ FIGURE ĐỘ PHÂN GIẢI CAO
fig = figure('Name', 'HIL C2000: Chi Tiet Calib Tu Ke (2 Cai Bua) & Boresight Toi Thieu (5 m/s)', ...
    'Color', 'w', 'Position', [40, 35, 1460, 890]);

%% -------------------------------------------------------------------------
% SUBPLOT 1: QUỸ ĐẠO 3D CẬN CẢNH (3D CLOSE-UP VIEW)
% -------------------------------------------------------------------------
subplot(2, 2, 1);
plot3(p_true_cal(:, 2), p_true_cal(:, 1), p_true_cal(:, 3), 'b-', 'LineWidth', 2.2); hold on;
plot3(p_est_cal(:, 2),  p_est_cal(:, 1),  p_est_cal(:, 3),  'm--', 'LineWidth', 1.8);
plot3(wy_cal, wx_cal, wz_cal, 'k:', 'LineWidth', 1.0);
plot3(wy_cal, wx_cal, wz_cal, 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');

% Mặt phẳng mặt nước biển z = 0m (lam nhạt trong suốt)
e_min = min([p_true_cal(:, 2); wy_cal]) - 10;
e_max = max([p_true_cal(:, 2); wy_cal]) + 10;
n_min = min([p_true_cal(:, 1); wx_cal]) - 10;
n_max = max([p_true_cal(:, 1); wx_cal]) + 10;
patch([e_min e_max e_max e_min], [n_min n_min n_max n_max], [0 0 0 0], ...
    [0.4 0.8 1.0], 'FaceAlpha', 0.16, 'EdgeColor', [0.2 0.6 0.9], 'LineStyle', ':', 'DisplayName', 'Mặt nước biển (z=0m)');

% Đánh dấu các mốc chính
plot3(p_true_cal(1, 2), p_true_cal(1, 1), p_true_cal(1, 3), 'gp', ...
    'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', 'Xuất phát (0s, z=0m)');

idx_m1 = find(t_cal >= t_p2, 1);
if ~isempty(idx_m1)
    plot3(p_true_cal(idx_m1, 2), p_true_cal(idx_m1, 1), p_true_cal(idx_m1, 3), 'k^', ...
        'MarkerSize', 8, 'MarkerFaceColor', [1.0 0.6 0.2], 'DisplayName', sprintf('Hết Calib Từ Kế -> Trồi nổi (%.0fs)', t_p2));
end

idx_m2 = find(t_cal >= t_p3, 1);
if ~isempty(idx_m2)
    plot3(p_true_cal(idx_m2, 2), p_true_cal(idx_m2, 1), p_true_cal(idx_m2, 3), 'c^', ...
        'MarkerSize', 9, 'MarkerFaceColor', 'c', 'DisplayName', sprintf('Trồi nổi z=0m & Tăng tốc 5m/s (%.0fs)', t_p3));
end

idx_m3 = find(t_cal >= t_gnss, 1);
if ~isempty(idx_m3)
    plot3(p_true_cal(idx_m3, 2), p_true_cal(idx_m3, 1), p_true_cal(idx_m3, 3), 'kh', ...
        'MarkerSize', 9, 'MarkerFaceColor', [0.2 0.9 0.2], 'DisplayName', sprintf('Lock GNSS COG 5m/s (%.0fs)', t_gnss));
end

idx_m4 = find(t_cal >= t_p4, 1);
if ~isempty(idx_m4)
    plot3(p_true_cal(idx_m4, 2), p_true_cal(idx_m4, 1), p_true_cal(idx_m4, 3), 'kd', ...
        'MarkerSize', 9, 'MarkerFaceColor', 'y', 'DisplayName', sprintf('Lặn chính & Cắt GNSS (%.0fs)', t_p4));
end

set(gca, 'ZDir', 'reverse'); grid on; box on;
xlabel('East (m)', 'FontWeight', 'bold');
ylabel('North (m)', 'FontWeight', 'bold');
zlabel('Down - Độ sâu (m)', 'FontWeight', 'bold');
title('1. QUỸ ĐẠO 3D CẬN CẢNH: 2 CÁI BÚA (z=6m) + BƠI NỔI 5 m/s (z=0m)', 'FontSize', 11, 'FontWeight', 'bold');
legend('Tàu thật (Fossen 6-DOF)', 'C2000 ES-EKF 100Hz', 'Đường nối WP', 'Waypoints', ...
    'Mặt nước (z=0m)', 'Xuất phát (0s)', sprintf('Trồi nổi (%.0fs)', t_p2), sprintf('Nổi mặt nước (%.0fs)', t_p3), ...
    sprintf('Lock GNSS (%.0fs)', t_gnss), sprintf('Lặn chính (%.0fs)', t_p4), 'Location', 'northeast', 'FontSize', 7.5);
view(-35, 25);

%% -------------------------------------------------------------------------
% SUBPLOT 2: HÌNH CHIẾU BẰNG 2D MẶT NGANG (NORTH VS EAST)
% -------------------------------------------------------------------------
subplot(2, 2, 2);
plot(p_true_cal(:, 2), p_true_cal(:, 1), 'b-', 'LineWidth', 2.0); hold on;
plot(p_est_cal(:, 2),  p_est_cal(:, 1),  'm--', 'LineWidth', 1.6);
plot(wy_cal, wx_cal, 'k:', 'LineWidth', 1.0);
plot(wy_cal, wx_cal, 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');

% Điểm xuất phát và các mốc
plot(0, 0, 'gp', 'MarkerSize', 11, 'MarkerFaceColor', 'g');
if ~isempty(idx_m1), plot(p_true_cal(idx_m1, 2), p_true_cal(idx_m1, 1), 'k^', 'MarkerSize', 8, 'MarkerFaceColor', [1.0 0.6 0.2]); end
if ~isempty(idx_m2), plot(p_true_cal(idx_m2, 2), p_true_cal(idx_m2, 1), 'c^', 'MarkerSize', 8, 'MarkerFaceColor', 'c'); end
if ~isempty(idx_m4), plot(p_true_cal(idx_m4, 2), p_true_cal(idx_m4, 1), 'kd', 'MarkerSize', 8, 'MarkerFaceColor', 'y'); end

% Chú thích trên mặt bằng
text(30, 35, {'\bfP1: BORESIGHT CHỮ S', 'Mặt nước z=0m (0->95s), v=4.8m/s', 'v_{sway}=\pm0.6 m/s -> Roll\le0.3°'}, 'Color', [0 0.3 0.8], 'FontSize', 8, 'FontWeight', 'bold');
text(430, 80, {'\bfP2: CÁI BÚA 1 (Nới rộng)', 'z=6m (95->360s)', 'Cán d=60m, Rộng 45m, Đỉnh 165m'}, 'Color', [0 0.5 0], 'FontSize', 8);
text(535, 80, {'\bfP2: CÁI BÚA 2 (Nới rộng)', 'z=6m (360->620s)', 'Quét đủ 4 hướng la bàn'}, 'Color', [0 0.5 0], 'FontSize', 8);

grid on; box on;
xlabel('East (m)', 'FontWeight', 'bold');
ylabel('North (m)', 'FontWeight', 'bold');
title('2. HÌNH CHIẾU BẰNG 2D: P1 BORESIGHT CHỮ S (z=0m) & P2 HAI CÁI BÚA TỪ KẾ (z=6m)', 'FontSize', 11, 'FontWeight', 'bold');
legend('Tàu thật', 'C2000 ES-EKF', 'Đường nối WP', 'Waypoints', 'Start (0,0)', 'Location', 'southeast', 'FontSize', 8);

%% -------------------------------------------------------------------------
% SUBPLOT 3: ĐỘ SÂU z(t) THEO THỜI GIAN
% -------------------------------------------------------------------------
subplot(2, 2, 3);
set(gca, 'YDir', 'reverse'); hold on;

% Tô màu phân vùng các Pha
patch([0 t_p1 t_p1 0], [-2 -2 18 18], [0.82 0.95 1.00], 'FaceAlpha', 0.6, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch([t_p1 t_p2 t_p2 t_p1], [-2 -2 18 18], [0.88 1.00 0.90], 'FaceAlpha', 0.5, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch([t_p2 t_cal_max t_cal_max t_p2], [-2 -2 18 18], [0.95 0.88 0.95], 'FaceAlpha', 0.5, 'EdgeColor', 'none', 'HandleVisibility', 'off');

% Đường độ sâu
plot(t_cal, p_true_cal(:, 3), 'b-', 'LineWidth', 2.2);
plot(t_cal, p_est_cal(:, 3),  'm--', 'LineWidth', 1.8);

yline(0, 'c-', 'Mặt nước biển (z = 0m)', 'LineWidth', 1.8);
yline(6.0, 'k:', 'Độ sâu cố định Calib Từ Kế (z = 6.0m)', 'LineWidth', 1.2);

xline(t_p1, 'k--', sprintf('P1->P2 Lặn 6m (%.0fs)', t_p1), 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(t_p2, 'm--', sprintf('P2->P3 Lặn chính 5km (%.0fs)', t_p2), 'LineWidth', 1.5, 'HandleVisibility', 'off');

text(5,              15.5, {'\bfP1: BORESIGHT CHỮ S (z=0m)', 'Roll, Pitch, Yaw \le 0.3°'}, 'FontSize', 8.5, 'Color', [0 0.3 0.8], 'FontWeight', 'bold');
text(t_p1 + 20,      15.5, {'\bfP2: CALIB TỪ KẾ 2 CÁI BÚA', 'z = 6.0m nới rộng (95->620s)'}, 'FontSize', 8.5, 'Color', [0 0.5 0], 'FontWeight', 'bold');
text(t_p2 + 5,       15.5, {'\bfP3: LẶN SÂU', 'Tuần tra 5.0 km'}, 'FontSize', 8, 'Color', [0.6 0 0.6]);

ylim([-1.5, 17.5]); xlim([0, t_cal_max]);
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold');
ylabel('Độ sâu z (m) [0m = Mặt nước]', 'FontWeight', 'bold');
title('3. PROFILE ĐỘ SÂU z(t): P1 MẶT NƯỚC (BORESIGHT) -> P2 z=6m (CALIB TỪ KẾ)', 'FontSize', 11, 'FontWeight', 'bold');
legend('Độ sâu thực tế (Fossen 6-DOF)', 'Độ sâu ước lượng (C2000 ES-EKF)', 'Mặt nước (z = 0m)', ...
    'Location', 'southwest', 'FontSize', 8);

%% -------------------------------------------------------------------------
% SUBPLOT 4: GÓC HƯỚNG YAW (QUÉT 4 HƯỚNG 0-90-180-270°) & VẬN TỐC TIẾN u
% -------------------------------------------------------------------------
subplot(2, 2, 4);
yyaxis left;
yaw_true_deg = rad2deg(euler_true(idx_cal, 3));
yaw_est_deg  = rad2deg(euler_est(idx_cal, 3));
plot(t_cal, yaw_true_deg, 'b-', 'LineWidth', 1.8); hold on;
plot(t_cal, yaw_est_deg,  'm--', 'LineWidth', 1.4);
ylabel('Góc Hướng Yaw \psi (độ)', 'FontWeight', 'bold', 'Color', 'b');
ylim([-190, 190]);
yline(0,   'k:');
yline(90,  'b:', 'Đông (90°)');
yline(-90, 'b:', 'Tây (-90°)');
yline(180, 'b:', 'Nam (180°)');

yyaxis right;
if isfield(d, 'vel_true_hist')
    u_speed = sqrt(sum(d.vel_true_hist(idx_cal, 1:2).^2, 2));
else
    u_speed = [0; sqrt(diff(p_true_cal(:,1)).^2 + diff(p_true_cal(:,2)).^2) ./ max(1e-4, diff(t_cal))];
end
plot(t_cal, u_speed, 'Color', [0.85 0.35 0.0], 'LineWidth', 1.8);
ylabel('Vận tốc di chuyển (m/s)', 'FontWeight', 'bold', 'Color', [0.85 0.35 0.0]);
ylim([0, 6.0]);
yline(5.0, 'r--', 'Vận tốc Calib Boresight = 5.0 m/s', 'LineWidth', 1.4);

xline(t_p2, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(t_p3, 'g--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(t_p4, 'm--', 'LineWidth', 1.2, 'HandleVisibility', 'off');

xlim([0, t_cal_max]);
grid on; box on;
xlabel('Thời gian (s)', 'FontWeight', 'bold');
title('4. GÓC HƯỚNG YAW (QUÉT ĐỦ 4 HƯỚNG ĐÔNG TÂY NAM BẮC) & VẬN TỐC 5 m/s', 'FontSize', 11, 'FontWeight', 'bold');
legend('Yaw thật', 'Yaw C2000 EKF', 'Vận tốc thật (m/s)', 'Location', 'northwest', 'FontSize', 8);

rotate3d(fig, 'on');

%% LƯU HÌNH ẢNH
if isfield(d, 'hil_dir') && exist(d.hil_dir, 'dir')
    out_png = fullfile(d.hil_dir, 'fig8_hil_chi_tiet_hieu_chuan_5pha.png');
    saveas(fig, out_png);
    fprintf('-> Đã lưu ảnh: %s\n', out_png);
end

end
