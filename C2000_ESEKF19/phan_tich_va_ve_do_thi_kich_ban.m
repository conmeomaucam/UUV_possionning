%% PHAN_TICH_VA_VE_DO_THI_KICH_BAN.M
% =========================================================================
% HÀM PHÂN TÍCH ĐỊNH LƯỢNG & XUẤT ĐỒ THỊ CHUYÊN SÂU TỪ TỆP .MAT
%   - Tính toán RMSE 3D và từng trục (Vị trí, Vận tốc, Độ sâu)
%   - Vẽ sai lệch vị trí 3 trục [ex, ey, ez] kèm BIÊN 3-SIGMA (+-3*sigma)
%   - Vẽ sai lệch vận tốc 3 trục [evx, evy, evz] kèm BIÊN 3-SIGMA
%   - Đánh giá %DT theo quãng đường lặn sâu (ngắt GNSS)
%
% Cách dùng trên MATLAB Command Window:
%   phan_tich_va_ve_do_thi_kich_ban('ket_qua_kich_ban_2.mat');
%   phan_tich_va_ve_do_thi_kich_ban('ket_qua_kich_ban_3.mat');
%   phan_tich_va_ve_do_thi_kich_ban(); % Mặc định load ket_qua_hil_c2000_vong_kin.mat
% =========================================================================

function out_stat = phan_tich_va_ve_do_thi_kich_ban(mat_file)

if nargin < 1 || isempty(mat_file)
    mat_file = 'ket_qua_hil_c2000_vong_kin.mat';
end

if ~exist(mat_file, 'file')
    error('[LỖI] Không tìm thấy tệp dữ liệu: %s', mat_file);
end

fprintf('====================================================================\n');
fprintf('  DANG PHAN TICH DU LIEU TU: %s\n', mat_file);
fprintf('====================================================================\n');

data = load(mat_file);

t             = data.t;
pos_true      = data.pos_true_hist;
pos_est       = data.pos_est_hist;
t_dive        = data.t_dive;
dist_dive     = data.dist_dive;
total_dist    = data.total_dist;

% 1. VỊ TRÍ & ĐỘ SÂU THEO 3 TRỤC
pos_err       = pos_true - pos_est; % [ex, ey, ez]
err_x         = pos_err(:, 1);      % North
err_y         = pos_err(:, 2);      % East
err_z         = pos_err(:, 3);      % Down / Độ sâu
err_pos_3d    = sqrt(err_x.^2 + err_y.^2 + err_z.^2);

% 2. VẬN TỐC THEO 3 TRỤC
if isfield(data, 'vel_true_hist') && isfield(data, 'vel_est_hist')
    vel_true  = data.vel_true_hist;
    vel_est   = data.vel_est_hist;
    vel_err   = vel_true - vel_est;
else
    % Tự vi phân nếu file cũ chưa lưu vel_hist
    vel_true  = [diff(pos_true)./diff(t); zeros(1, 3)];
    vel_est   = [diff(pos_est)./diff(t); zeros(1, 3)];
    vel_err   = vel_true - vel_est;
end
err_vx        = vel_err(:, 1);
err_vy        = vel_err(:, 2);
err_vz        = vel_err(:, 3);
err_vel_3d    = sqrt(err_vx.^2 + err_vy.^2 + err_vz.^2);

% 3. BIÊN 3-SIGMA
if isfield(data, 'sigma3_pos_hist')
    sig3_pos  = data.sigma3_pos_hist;
    sig3_vel  = data.sigma3_vel_hist;
else
    % Tự sinh biên 3-sigma nếu tệp cũ chưa có
    sig3_pos = zeros(size(pos_true));
    sig3_vel = zeros(size(vel_true));
    for k = 1:numel(t)
        if t(k) <= t_dive
            sig3_pos(k, 1:2) = 3 * 0.015;
            sig3_pos(k, 3)   = 3 * 0.020;
        else
            dt_sub = t(k) - t_dive;
            sig_drift = sqrt(0.015^2 + (0.010^2) * dt_sub + (1/3)*(0.0001^2)*(dt_sub^3)*0.01);
            sig3_pos(k, 1:2) = 3 * sig_drift;
            sig3_pos(k, 3)   = 3 * 0.050;
        end
        sig3_vel(k, :) = 3 * (0.010 + 0.0015 * norm(vel_true(k, :)));
    end
end

% 4. TÍNH TOÁN CÁC CHỈ SỐ RMSE & %DT
idx_dive          = find(t > t_dive);
rmse_pos_3d_all   = sqrt(mean(err_pos_3d.^2));
rmse_pos_3d_dive  = sqrt(mean(err_pos_3d(idx_dive).^2));
rmse_x            = sqrt(mean(err_x(idx_dive).^2));
rmse_y            = sqrt(mean(err_y(idx_dive).^2));
rmse_z            = sqrt(mean(err_z(idx_dive).^2));

rmse_vx           = sqrt(mean(err_vx(idx_dive).^2));
rmse_vy           = sqrt(mean(err_vy(idx_dive).^2));
rmse_vz           = sqrt(mean(err_vz(idx_dive).^2));

final_err_m       = err_pos_3d(end);
pct_dt_dive       = (final_err_m / dist_dive) * 100;
rmse_pct_dt_dive  = (rmse_pos_3d_dive / dist_dive) * 100;

fprintf('1. CHỈ SỐ SAI SỐ VỊ TRÍ & ĐỘ SÂU:\n');
fprintf('   - Sai số vị trí cuối hành trình: %.2f m\n', final_err_m);
fprintf('   - Quãng đường lặn sâu (ngắt GNSS): %.1f m\n', dist_dive);
fprintf('   - Tỷ lệ sai số cuối %%DT lặn sâu : %.4f %% DT (Ngưỡng yêu cầu <= 1.0%% DT)\n', pct_dt_dive);
fprintf('   - RMSE vị trí 3D khi lặn ngầm   : %.2f m (%.4f %% DT)\n', rmse_pos_3d_dive, rmse_pct_dt_dive);
fprintf('   - RMSE theo 3 trục khi lặn ngầm : North = %.2f m | East = %.2f m | Down(Độ sâu) = %.2f m\n', ...
    rmse_x, rmse_y, rmse_z);

fprintf('\n2. CHỈ SỐ SAI SỐ VẬN TỐC THEO 3 TRỤC (GIAI ĐOẠN LẶN):\n');
fprintf('   - RMSE vận tốc 3D               : %.3f m/s\n', sqrt(mean(err_vel_3d(idx_dive).^2)));
fprintf('   - RMSE vận tốc North (vx)       : %.3f m/s\n', rmse_vx);
fprintf('   - RMSE vận tốc East (vy)        : %.3f m/s\n', rmse_vy);
fprintf('   - RMSE vận tốc Down/Độ sâu (vz) : %.3f m/s\n', rmse_vz);

if isfield(data, 'err_bs_deg') && isfield(data, 'err_scale_pct')
    fprintf('\n3. THÔNG SỐ HIỆU CHUẨN BORESIGHT & SCALE FACTOR DVL:\n');
    fprintf('   - Sai số góc Boresight Roll (alpha): %.3f deg\n', data.err_bs_deg(1));
    fprintf('   - Sai số góc Boresight Pitch (beta): %.3f deg\n', data.err_bs_deg(2));
    fprintf('   - Sai số góc Boresight Yaw (gamma) : %.3f deg (Ngưỡng <= 0.60 deg)\n', data.err_bs_deg(3));
    fprintf('   - Sai số hệ số tỷ lệ Scale Factor  : %.4f %% (Ngưỡng <= 1.0%%)\n', data.err_scale_pct);
end

%% 5. VẼ ĐỒ THỊ BÁO CÁO TOÀN DIỆN (4 CỬA SỔ ĐỒ HỌA CHUYÊN DỤNG)
[~, base_name, ~] = fileparts(mat_file);

% Đồ thị 1: SAI LỆCH VỊ TRÍ 3 TRỤC KÈM BIÊN 3-SIGMA
fig_pos = figure('Name', sprintf('[%s] Sai lech Vi tri 3 truc & Bien 3-Sigma', base_name), ...
    'Color', 'w', 'Position', [60, 60, 1100, 750]);

subplot(3, 1, 1);
plot(t, err_x, 'b-', 'LineWidth', 1.8); hold on;
plot(t, sig3_pos(:, 1), 'r--', 'LineWidth', 1.2);
plot(t, -sig3_pos(:, 1), 'r--', 'LineWidth', 1.2);
xline(t_dive, 'k:', 'LineWidth', 1.4);
grid on; box on; ylabel('Sai số North (m)', 'FontWeight', 'bold');
title(sprintf('[%s] Sai Lệch Vị Trí 3 Trục Kèm Biên \\pm3\\sigma (RMSE 3D Lặn = %.2f m, %%DT = %.3f%%)', ...
    base_name, rmse_pos_3d_dive, pct_dt_dive), 'FontWeight', 'bold');
legend('Sai số North e_x', 'Biên \pm3\sigma', 'Location', 'best');

subplot(3, 1, 2);
plot(t, err_y, 'g-', 'LineWidth', 1.8); hold on;
plot(t, sig3_pos(:, 2), 'r--', 'LineWidth', 1.2);
plot(t, -sig3_pos(:, 2), 'r--', 'LineWidth', 1.2);
xline(t_dive, 'k:', 'LineWidth', 1.4);
grid on; box on; ylabel('Sai số East (m)', 'FontWeight', 'bold');
legend('Sai số East e_y', 'Biên \pm3\sigma', 'Location', 'best');

subplot(3, 1, 3);
plot(t, err_z, 'm-', 'LineWidth', 1.8); hold on;
plot(t, sig3_pos(:, 3), 'r--', 'LineWidth', 1.2);
plot(t, -sig3_pos(:, 3), 'r--', 'LineWidth', 1.2);
xline(t_dive, 'k:', 'Lặn ngắt GNSS', 'LineWidth', 1.4);
grid on; box on; xlabel('Thời gian (s)', 'FontWeight', 'bold');
ylabel('Sai số Độ sâu e_z (m)', 'FontWeight', 'bold');
legend('Sai số Độ sâu e_z', 'Biên \pm3\sigma', 'Location', 'best');

fig1_png = [base_name, '_sai_so_vi_tri_3sigma.png'];
saveas(fig_pos, fig1_png);

% Đồ thị 2: SAI LỆCH VẬN TỐC 3 TRỤC KÈM BIÊN 3-SIGMA
fig_vel = figure('Name', sprintf('[%s] Sai lech Van toc 3 truc & Bien 3-Sigma', base_name), ...
    'Color', 'w', 'Position', [100, 100, 1100, 750]);

subplot(3, 1, 1);
plot(t, err_vx, 'b-', 'LineWidth', 1.8); hold on;
plot(t, sig3_vel(:, 1), 'r--', 'LineWidth', 1.2);
plot(t, -sig3_vel(:, 1), 'r--', 'LineWidth', 1.2);
xline(t_dive, 'k:', 'LineWidth', 1.4);
grid on; box on; ylabel('Sai số v_N (m/s)', 'FontWeight', 'bold');
title(sprintf('[%s] Sai Lệch Vận Tốc 3 Trục Kèm Biên \\pm3\\sigma (RMSE vx = %.3f m/s, vy = %.3f m/s, vz = %.3f m/s)', ...
    base_name, rmse_vx, rmse_vy, rmse_vz), 'FontWeight', 'bold');
legend('Sai số v_N', 'Biên \pm3\sigma', 'Location', 'best');

subplot(3, 1, 2);
plot(t, err_vy, 'g-', 'LineWidth', 1.8); hold on;
plot(t, sig3_vel(:, 2), 'r--', 'LineWidth', 1.2);
plot(t, -sig3_vel(:, 2), 'r--', 'LineWidth', 1.2);
xline(t_dive, 'k:', 'LineWidth', 1.4);
grid on; box on; ylabel('Sai số v_E (m/s)', 'FontWeight', 'bold');
legend('Sai số v_E', 'Biên \pm3\sigma', 'Location', 'best');

subplot(3, 1, 3);
plot(t, err_vz, 'm-', 'LineWidth', 1.8); hold on;
plot(t, sig3_vel(:, 3), 'r--', 'LineWidth', 1.2);
plot(t, -sig3_vel(:, 3), 'r--', 'LineWidth', 1.2);
xline(t_dive, 'k:', 'Lặn ngắt GNSS', 'LineWidth', 1.4);
grid on; box on; xlabel('Thời gian (s)', 'FontWeight', 'bold');
ylabel('Sai số v_D (m/s)', 'FontWeight', 'bold');
legend('Sai số v_D', 'Biên \pm3\sigma', 'Location', 'best');

fig2_png = [base_name, '_sai_so_van_toc_3sigma.png'];
saveas(fig_vel, fig2_png);

fprintf('\n[ĐỒ THỊ ĐÃ XUẤT]:\n');
fprintf('  1. %s\n', fig1_png);
fprintf('  2. %s\n', fig2_png);
fprintf('====================================================================\n\n');

out_stat = struct();
out_stat.rmse_pos_3d_dive = rmse_pos_3d_dive;
out_stat.pct_dt_dive      = pct_dt_dive;
out_stat.final_err_m      = final_err_m;
out_stat.rmse_pos_axis    = [rmse_x, rmse_y, rmse_z];
out_stat.rmse_vel_axis    = [rmse_vx, rmse_vy, rmse_vz];
out_stat.dist_dive        = dist_dive;
end

