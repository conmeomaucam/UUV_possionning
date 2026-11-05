%% RUN_5_MISSION_SCENARIOS.M
% Kịch bản tự động kiểm thử & nghiệm thu 05 Kịch bản Nhiệm vụ Vòng Kín (Closed-Loop HIL/SIL)
% theo đúng yêu cầu kỹ thuật trong đề bài TEST/nhiemvu/baf9e3dc7fe2ffbca6f3.jpg

clc; close all;
fprintf('=========================================================================================\n');
fprintf('   CHƯƠNG TRÌNH KIỂM THỬ & NGHIỆM THU 05 KỊCH BẢN NHIỆM VỤ VÒNG KÍN (TI C2000 HIL/SIL)\n');
fprintf('=========================================================================================\n\n');

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
if exist(fullfile(script_dir, 'C2000_ESEKF19'), 'dir')
    project_root = script_dir;
    hil_dir      = fullfile(project_root, 'C2000_ESEKF19');
else
    hil_dir      = script_dir;
    project_root = fileparts(hil_dir);
end
addpath(project_root);
addpath(hil_dir);

scenarios = cell(5, 1);

% --- Kịch bản 1: Danh định (Nominal 30+ phút) ---
s1 = struct();
s1.name           = 'KB1: Danh dinh (Nominal 1.5 m/s)';
s1.seed           = 2026;
s1.T_final        = 1880.0;
s1.true_scale     = 0.015;
s1.true_boresight = deg2rad([1.5; -2.0; 3.0]);
s1.quiet          = true;
scenarios{1}      = s1;

% --- Kịch bản 2: Thay đổi vận tốc hành trình mạnh ---
s2 = struct();
s2.name             = 'KB2: Bien thien van toc (1.1->1.8 m/s)';
s2.seed             = 2027;
s2.T_final          = 1880.0;
s2.true_scale       = 0.018;
s2.true_boresight   = deg2rad([1.2; -1.8; 2.5]);
s2.Vc_init          = 0.60;
s2.speed_profile_fn = @(t_now, wp_idx) round(1280 + 220 * sin(2*pi*t_now / 180.0));
s2.quiet            = true;
scenarios{2}        = s2;

% --- Kịch bản 3: Cơ động đổi hướng gắt (Zig-Zag 3D) ---
s3 = struct();
s3.name           = 'KB3: Doi huong Zig-Zag 3D gat';
s3.seed           = 2028;
s3.T_final        = 1880.0;
s3.true_scale     = -0.014;
s3.true_boresight = deg2rad([-1.6; 1.8; -2.6]);
s3.wpt.pos.x      = [  0,  10, -45,  45,  55, -45,  15,  -60, -140,   40,  240,  160,  380 ];
s3.wpt.pos.y      = [  0, 110, 250, 400, 170, 560, 720,  940, 1340, 1690, 2050, 2540, 2950 ];
s3.wpt.pos.z      = [  0,   0,   0,   0,   0,   0,   0,   15,   90,  105,   45,   65,   50 ];
s3.quiet          = true;
scenarios{3}      = s3;

% --- Kịch bản 4: Sai số lắp đặt Boresight & Scale Factor cực đại ---
s4 = struct();
s4.name           = 'KB4: Sai so Boresight/Scale lon';
s4.seed           = 2029;
s4.T_final        = 1880.0;
s4.true_scale     = -0.022;
s4.true_boresight = deg2rad([-2.4; 2.2; -2.8]);
s4.quiet          = true;
scenarios{4}      = s4;

% --- Kịch bản 5: Nhiễu cảm biến khắc nghiệt (1.5x) & Rớt gói DVL ngẫu nhiên (5%) ---
s5 = struct();
s5.name           = 'KB5: Nhieu 1.5x & Mat goi DVL 5%';
s5.seed           = 2030;
s5.T_final        = 1880.0;
s5.true_scale     = 0.020;
s5.true_boresight = deg2rad([2.0; -1.5; 2.4]);
s5.noise_mult     = 1.5;
s5.dvl_drop_prob  = 0.05;
s5.ba_true        = [0.012; -0.015; 0.010];
s5.quiet          = true;
scenarios{5}      = s5;

results = cell(5, 1);

for k = 1:5
    sc = scenarios{k};
    fprintf('[%d/5] Đang chạy kiểm thử vòng kín: %-38s ... ', k, sc.name);
    t_start = tic;
    res_k = run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', sc);
    res_k.name = sc.name;
    results{k} = res_k;
    fprintf('Xong (%.1fs) | RMSE 3D = %.3f%% DT | Scale Err = %.3f%% | Max BS Err = %.3f° | Overrun = %d -> %s\n', ...
        toc(t_start), res_k.rmse_pos_pct_dt, res_k.err_scale_pct, res_k.max_err_bs_deg, ...
        res_k.total_overruns, iif_str(res_k.pass_all, 'PASS', 'FAIL'));
end

fprintf('\n========================================================================================================================\n');
fprintf('                         BẢNG TỔNG HỢP NGHIỆM THU 05 KỊCH BẢN NHIỆM VỤ TRÊN TI C2000 (100 Hz)\n');
fprintf('========================================================================================================================\n');
fprintf('%-34s | %-10s | %-12s | %-11s | %-15s | %-10s | %-8s | %-6s\n', ...
    'Kịch bản kiểm thử', 'Quãng đường', 'RMSE 3D(%DT)', 'Scale Err(%)', 'BS Err R/P/Y(°)', 'T_max(us)', 'Overrun', 'Kết quả');
fprintf('------------------------------------------------------------------------------------------------------------------------\n');

for k = 1:5
    r = results{k};
    bs_str = sprintf('%.2f/%.2f/%.2f', r.err_bs_deg(1), r.err_bs_deg(2), r.err_bs_deg(3));
    fprintf('%-34s | %8.0f m | %9.3f %%  | %9.4f %% | %-15s | %7.0f us | %7d | %-6s\n', ...
        r.name, r.total_dist_m, r.rmse_pos_pct_dt, r.err_scale_pct, bs_str, ...
        r.max_calc_us, r.total_overruns, iif_str(r.pass_all, 'PASS', 'FAIL'));
end
fprintf('------------------------------------------------------------------------------------------------------------------------\n');
fprintf('Ngưỡng yêu cầu nhiệm vụ            |  >= 30 phút |   <= 1.000 %% |   <= 1.000 %% |   <= 0.60°/trục | <=10000 us |       0 |  PASS\n');
fprintf('========================================================================================================================\n');

save_5_path = fullfile(hil_dir, 'ket_qua_5_kich_ban_nhiem_vu.mat');
save(save_5_path, 'results', 'scenarios');
fprintf('Đã lưu kết quả nghiệm thu 05 kịch bản tại: %s\n', save_5_path);

fig_sum = figure('Name', 'Tong Hop Nghiem Thu 05 Kich Ban Nhiem Vu Tren TI C2000', ...
    'Color', 'w', 'Position', [60, 60, 1380, 800], 'Visible', 'on');

names_short   = {'KB1: Nominal', 'KB2: Doi van toc', 'KB3: ZigZag 3D', 'KB4: BS/Scale lon', 'KB5: Nhieu 1.5x'};
rmse_pct_vec  = cellfun(@(x) x.rmse_pos_pct_dt, results);
final_pct_vec = cellfun(@(x) x.final_pos_pct_dt, results);
scale_err_vec = cellfun(@(x) x.err_scale_pct, results);
bs_mat_deg    = cell2mat(cellfun(@(x) x.err_bs_deg(:)', results, 'UniformOutput', false));
tmax_vec_us   = cellfun(@(x) x.max_calc_us, results);
tmean_vec_us  = cellfun(@(x) x.mean_calc_us, results);

subplot(2, 2, 1);
b1 = bar([rmse_pct_vec, final_pct_vec], 'grouped');
b1(1).FaceColor = [0.15, 0.50, 0.80];
b1(2).FaceColor = [0.25, 0.75, 0.55];
hold on;
yline(1.0, 'r--', 'Nguong <= 1.0% DT', 'LineWidth', 2.0);
set(gca, 'XTickLabel', names_short, 'FontWeight', 'bold');
ylabel('Sai so vi tri 3D (% DT)');
ylim([0, 1.25]); grid on; box on;
title('1. Sai So Dinh Vi 3D (% Quang Duong Di Duoc)', 'FontSize', 11, 'FontWeight', 'bold');
legend('RMSE 3D (% DT)', 'Cuoi hanh trinh (% DT)', 'Gioi han 1.0% DT', 'Location', 'northwest');

subplot(2, 2, 2);
b2 = bar(bs_mat_deg, 'grouped');
b2(1).FaceColor = [0.85, 0.33, 0.10];
b2(2).FaceColor = [0.47, 0.67, 0.19];
b2(3).FaceColor = [0.00, 0.45, 0.74];
hold on;
yline(0.6, 'r--', 'Nguong <= 0.6 deg', 'LineWidth', 2.0);
set(gca, 'XTickLabel', names_short, 'FontWeight', 'bold');
ylabel('Sai so Boresight (deg)');
ylim([0, 0.75]); grid on; box on;
title('2. Sai So Uoc Luong Goc Boresight 3 Truc (Roll, Pitch, Yaw)', 'FontSize', 11, 'FontWeight', 'bold');
legend('Roll (\alpha)', 'Pitch (\beta)', 'Yaw (\gamma)', 'Gioi han 0.6^\circ', 'Location', 'northwest');

subplot(2, 2, 3);
b3 = bar(scale_err_vec, 0.5, 'FaceColor', [0.49, 0.18, 0.56]); hold on;
yline(1.0, 'r--', 'Nguong <= 1.0%', 'LineWidth', 2.0);
set(gca, 'XTickLabel', names_short, 'FontWeight', 'bold');
ylabel('Sai so Scale Factor (%)');
ylim([0, 1.25]); grid on; box on;
title('3. Sai So Uoc Luong He So Ty Le DVL (Scale Factor)', 'FontSize', 11, 'FontWeight', 'bold');
legend('Sai so Scale (%)', 'Gioi han 1.0%', 'Location', 'northwest');

subplot(2, 2, 4);
b4 = bar([tmean_vec_us, tmax_vec_us], 'grouped');
b4(1).FaceColor = [0.20, 0.65, 0.35];
b4(2).FaceColor = [0.93, 0.69, 0.13];
hold on;
yline(10000.0, 'r--', 'Deadline 100 Hz (10,000 us)', 'LineWidth', 2.0);
set(gca, 'XTickLabel', names_short, 'FontWeight', 'bold');
ylabel('Thoi gian tinh toan T_{calc} (\mus)');
ylim([0, 11500]); grid on; box on;
title('4. Thoi Gian Thuc Thi Chu Ky Tren C2000 (0 Overrun / 30+ Phut)', 'FontSize', 11, 'FontWeight', 'bold');
legend('T_{calc} Trung binh (\mus)', 'T_{calc} Cuc dai (\mus)', 'Deadline 10,000 \mus', 'Location', 'northwest');

fig_sum_png = fullfile(hil_dir, 'fig_tong_hop_5_kich_ban.png');
saveas(fig_sum, fig_sum_png);
fprintf('Đã xuất biểu đồ tổng hợp nghiệm thu 05 kịch bản tại: %s\n', fig_sum_png);

function out = iif_str(cond, a, b)
if cond, out = a; else, out = b; end
end
