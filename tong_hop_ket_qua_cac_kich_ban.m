%% TONG_HOP_KET_QUA_CAC_KICH_BAN.M
% =========================================================================
% TỔNG HỢP, SO SÁNH VÀ ĐÁNH GIÁ NGHIỆM THU CÁC KỊCH BẢN MÔ PHỎNG TI C2000
%   - Tự động nạp các tệp .mat: ket_qua_kich_ban_2..5 và ket_qua_hil_c2000_vong_kin (KB1)
%   - In bảng nghiệm thu chuẩn Viettel (TT.NCPT 1)
%   - Vẽ biểu đồ so sánh 4 ô trực quan: %DT, Sai số Boresight, Scale, Overrun
% =========================================================================

clc; close all;
fprintf('========================================================================================================================\n');
fprintf('                           BANG TONG HOP NGHIEM THU CAC KICH BAN TREN PHAN CUNG TI C2000\n');
fprintf('========================================================================================================================\n');

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end

files = {
    fullfile(script_dir, 'ket_qua_hil_c2000_vong_kin.mat'), 'KB 1: Chuan Co So (Stress-test 12 WP)';
    fullfile(script_dir, 'ket_qua_kich_ban_2.mat'),          'KB 2: Bien Thien Van Toc (2.2->3.2 m/s)';
    fullfile(script_dir, 'ket_qua_kich_ban_3.mat'),          'KB 3: Co Dong Zig-Zag 3D & Doi Doc';
    fullfile(script_dir, 'ket_qua_kich_ban_4.mat'),          'KB 4: Hai Luu Manh & Dong Cheo 120°';
    fullfile(script_dir, 'ket_qua_kich_ban_5.mat'),          'KB 5: Bien Dong Nhieu 1.5x & Rot DVL 5%'
};

valid_results = {};
names_plot    = {};
pct_dt_vec    = [];
rmse_3d_vec   = [];
scale_err_vec = [];
bs_mat_deg    = [];
overruns_vec  = [];

fprintf('%-38s | %-10s | %-11s | %-12s | %-16s | %-10s | %-6s\n', ...
    'Kich ban kiem thu', 'Quang duong', '%%DT Lan Sau', 'RMSE 3D (m)', 'BS Err R/P/Y(°)', 'Scale Err', 'Ket qua');
fprintf('------------------------------------------------------------------------------------------------------------------------\n');

for i = 1:size(files, 1)
    fpath = files{i, 1};
    fname = files{i, 2};
    
    if exist(fpath, 'file')
        try
            d = load(fpath);
            
            % Trich xuat thong so
            tot_dist = d.total_dist;
            dive_dist = d.dist_dive;
            pct_dt = d.pct_dt_dive;
            rmse_pos = d.rmse_pos_3d_m;
            bs_err = d.err_bs_deg;
            sc_err = d.err_scale_pct;
            ovr = d.total_overruns;
            
            pass = (pct_dt < 1.0) && (sc_err < 1.0) && all(bs_err < 0.6) && (ovr == 0);
            pass_str = 'PASS';
            if ~pass, pass_str = 'FAIL'; end
            
            bs_str = sprintf('%.2f/%.2f/%.2f', bs_err(1), bs_err(2), bs_err(3));
            fprintf('%-38s | %8.0f m | %9.3f %% | %10.2f m | %-16s | %8.3f %% | %-6s\n', ...
                fname, tot_dist, pct_dt, rmse_pos, bs_str, sc_err, pass_str);
            
            names_plot{end+1}   = sprintf('KB%d', i);
            pct_dt_vec(end+1)   = pct_dt;
            rmse_3d_vec(end+1)  = rmse_pos;
            scale_err_vec(end+1)= sc_err;
            bs_mat_deg(end+1,:) = bs_err(:)';
            overruns_vec(end+1) = ovr;
        catch
            fprintf('%-38s | [LỖI ĐỌC TỆP DỮ LIỆU]\n', fname);
        end
    else
        fprintf('%-38s | [CHƯA CHẠY / CHƯA CÓ DỮ LIỆU]\n', fname);
    end
end

fprintf('------------------------------------------------------------------------------------------------------------------------\n');
fprintf('Nguong yeu cau nghiem thu Viettel      | >= 30 phut |  <= 1.000 %% |              |   <= 0.60 deg   |  <= 1.000 %% |  PASS\n');
fprintf('========================================================================================================================\n\n');

% Ve do thi tong hop neu co it nhat 1 file
if ~isempty(pct_dt_vec)
    fig_sum = figure('Name', 'Tong Hop Ket Qua Nghiem Thu Cac Kich Ban Tren TI C2000', ...
        'Color', 'w', 'Position', [60, 60, 1300, 750]);
    
    n_kb = numel(pct_dt_vec);
    
    subplot(2, 2, 1);
    bar(pct_dt_vec, 0.45, 'FaceColor', [0.15, 0.50, 0.80]); hold on;
    yline(1.0, 'r--', 'Nguong Viettel <= 1.0% DT', 'LineWidth', 2.0);
    set(gca, 'XTick', 1:n_kb, 'XTickLabel', names_plot, 'FontWeight', 'bold');
    ylabel('Sai số vị trí (% DT lặn sâu)');
    ylim([0, max(1.2, max(pct_dt_vec)*1.3)]); grid on; box on;
    title('1. Sai Số Vị Trí %DT Lặn Sâu', 'FontSize', 11, 'FontWeight', 'bold');
    legend('% DT Lặn sâu', 'Ngưỡng 1.0% DT', 'Location', 'northwest');
    
    subplot(2, 2, 2);
    b2 = bar(bs_mat_deg, 'grouped');
    if numel(b2) >= 3
        b2(1).FaceColor = [0.85, 0.33, 0.10];
        b2(2).FaceColor = [0.47, 0.67, 0.19];
        b2(3).FaceColor = [0.00, 0.45, 0.74];
    end
    hold on;
    yline(0.6, 'r--', 'Nguong Viettel <= 0.6 deg', 'LineWidth', 2.0);
    set(gca, 'XTick', 1:n_kb, 'XTickLabel', names_plot, 'FontWeight', 'bold');
    ylabel('Sai số Boresight (deg)');
    ylim([0, 0.75]); grid on; box on;
    title('2. Sai Số Boresight 3 Trục (Roll / Pitch / Yaw)', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Roll (\alpha)', 'Pitch (\beta)', 'Yaw (\gamma)', 'Ngưỡng 0.6^\circ', 'Location', 'northwest');
    
    subplot(2, 2, 3);
    bar(scale_err_vec, 0.45, 'FaceColor', [0.49, 0.18, 0.56]); hold on;
    yline(1.0, 'r--', 'Nguong Viettel <= 1.0%', 'LineWidth', 2.0);
    set(gca, 'XTick', 1:n_kb, 'XTickLabel', names_plot, 'FontWeight', 'bold');
    ylabel('Sai số Scale Factor (%)');
    ylim([0, max(1.2, max(scale_err_vec)*1.5)]); grid on; box on;
    title('3. Sai Số Hội Tụ Hệ Số Tỷ Lệ DVL (Scale Factor)', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Scale Factor Error (%)', 'Ngưỡng 1.0%', 'Location', 'northwest');
    
    subplot(2, 2, 4);
    bar(overruns_vec, 0.45, 'FaceColor', [0.20, 0.70, 0.30]); hold on;
    yline(0, 'k-', 'LineWidth', 1.0);
    set(gca, 'XTick', 1:n_kb, 'XTickLabel', names_plot, 'FontWeight', 'bold');
    ylabel('Số chu kỳ quá hạn (Overrun)');
    ylim([0, 5]); grid on; box on;
    title('4. Kiểm Tra Tính Toán Thời Gian Thực (Overrun = 0)', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Số chu kỳ trễ hạn', 'Location', 'northeast');
    
    saveas(fig_sum, fullfile(script_dir, 'bieu_do_tong_hop_nghiem_thu.png'));
    fprintf('[ĐỒ THỊ ĐÃ XUẤT] bieu_do_tong_hop_nghiem_thu.png\n\n');
end

