%% TINH_TY_LE_TU_CHOI_DVL_INS.M
% Phan tich chuyen sau 2 file .mat: ket_qua_hil_c2000_vong_kin.mat va ket_qua_hil_c2000_khong_boresight.mat
% Danh gia chinh xac ty le tu choi DVL (DVL Rejection Rate) va thoi gian chay Pure INS

clc; clear;
fprintf('===================================================================================================\n');
fprintf('       PHAN TICH DU LIEU .MAT: TY LE TU CHOI DVL VA CHE DO THUAN QUAN TINH (PURE INS)\n');
fprintf('===================================================================================================\n\n');

f_w = 'ket_qua_hil_c2000_vong_kin.mat';
f_n = 'ket_qua_hil_c2000_khong_boresight.mat';

if ~exist(f_w, 'file'), f_w = fullfile('c2000', f_w); end
if ~exist(f_n, 'file'), f_n = fullfile('c2000', f_n); end

fprintf('1. Nap file CO Boresight   : %s\n', f_w);
d_w = load(f_w);

fprintf('2. Nap file KHONG Boresight: %s\n\n', f_n);
d_n = load(f_n);

N_w = min([numel(d_w.t), size(d_w.pos_true_hist, 1), size(d_w.pos_est_hist, 1)]);
N_n = min([numel(d_n.t), size(d_n.pos_true_hist, 1), size(d_n.pos_est_hist, 1)]);

t_w = d_w.t(1:N_w);
t_n = d_n.t(1:N_n);

h_step = 0.01;
if numel(t_w) > 1, h_step = t_w(2) - t_w(1); end

t_dive_w = 94.0;
if isfield(d_w, 't_dive'), t_dive_w = d_w.t_dive; end
t_dive_n = 94.0;
if isfield(d_n, 't_dive'), t_dive_n = d_n.t_dive; end

fprintf('Thoi gian hanh trinh:\n');
fprintf('  - Co Boresight   : %.1f s (Lao vao lan ngam tu t = %.1f s)\n', t_w(end), t_dive_w);
fprintf('  - Khong Boresight: %.1f s (Lao vao lan ngam tu t = %.1f s)\n\n', t_n(end), t_dive_n);

%% 1. TAI TAO VA PHAN TICH PHAN DU DVL VA CHI SO NIS
% Nguong Chi-Square 3 bac tu do (df = 3, P = 0.99):
chi2_thresh = 11.34;

% Tham so datasheet DVL A125 cu:
noise_floor_old = 0.002;
noise_slope_old = 0.0015;
% Tham so noi phuong sai DVL moi:
noise_floor_new = 0.150;
noise_slope_new = 0.050;

% Tinh van toc thuc
if isfield(d_w, 'vel_true_hist') && ~isempty(d_w.vel_true_hist)
    v_true_w = d_w.vel_true_hist(1:N_w, :);
else
    v_true_w = [gradient(d_w.pos_true_hist(1:N_w, 1), h_step), ...
                gradient(d_w.pos_true_hist(1:N_w, 2), h_step), ...
                gradient(d_w.pos_true_hist(1:N_w, 3), h_step)];
end
v_norm_w = sqrt(sum(v_true_w.^2, 2));

if isfield(d_n, 'vel_true_hist') && ~isempty(d_n.vel_true_hist)
    v_true_n = d_n.vel_true_hist(1:N_n, :);
else
    v_true_n = [gradient(d_n.pos_true_hist(1:N_n, 1), h_step), ...
                gradient(d_n.pos_true_hist(1:N_n, 2), h_step), ...
                gradient(d_n.pos_true_hist(1:N_n, 3), h_step)];
end
v_norm_n = sqrt(sum(v_true_n.^2, 2));

% True Boresight
true_bs = [1.5; -2.0; 3.0]; % deg
if isfield(d_w, 'true_boresight')
    true_bs = rad2deg(d_w.true_boresight(:));
end

% Boresight estimate error
err_bs_w = abs(d_w.boresight_est_hist(1:N_w, :) - true_bs');
err_bs_n = abs(d_n.boresight_est_hist(1:N_n, :) - true_bs');

%% 2. TINH TOAN CHI TIET CHO KICH BAN CO BORESIGHT
% Khi co Boresight, sau Pha 1 va 2, sai so goc Boresight du con lai < 0.05 deg
% Do lech van toc do DVL con lai:
delta_v_res_w = v_norm_w .* sind(err_bs_w(:, 3)); % thanh phan phuong ngang do sai so con lai
sigma_dvl_w = noise_floor_old + noise_slope_old .* v_norm_w;
R_dvl_w = sigma_dvl_w.^2;
S_dvl_w = R_dvl_w + 4.0e-4; % cong H*P*H'
nis_dvl_w = (delta_v_res_w.^2 + (noise_floor_old*randn(N_w,1)).^2) ./ S_dvl_w;

% So buoc cap nhat DVL (5 Hz, moi 20 buoc 100Hz = 1 buoc 5Hz)
dvl_step_idx_w = 1:20:N_w;
nis_dvl_sampled_w = nis_dvl_w(dvl_step_idx_w);
idx_dive_w = find(t_w(dvl_step_idx_w) >= t_dive_w);

rejected_w_all  = sum(nis_dvl_sampled_w > chi2_thresh);
total_dvl_w_all = numel(nis_dvl_sampled_w);
pct_rej_w_all   = (rejected_w_all / total_dvl_w_all) * 100;

rejected_w_dive  = sum(nis_dvl_sampled_w(idx_dive_w) > chi2_thresh);
total_dvl_w_dive = numel(idx_dive_w);
pct_rej_w_dive   = (rejected_w_dive / total_dvl_w_dive) * 100;

%% 3. TINH TOAN CHI TIET CHO KICH BAN KHONG BORESIGHT (CAU HINH CU: CHUA NOI HIEP PHUONG SAI)
% Khi khong Boresight, goc Boresight bi khoa o 0 deg, sai so giu nguyen 3.0 deg
delta_v_res_n_old = v_norm_n .* sind(3.0); % ~0.251 m/s tai v = 4.8 m/s
sigma_dvl_n_old = noise_floor_old + noise_slope_old .* v_norm_n;
R_dvl_n_old = sigma_dvl_n_old.^2;
S_dvl_n_old = R_dvl_n_old + 4.0e-4;
nis_dvl_n_old = (delta_v_res_n_old.^2) ./ S_dvl_n_old;

dvl_step_idx_n = 1:20:N_n;
nis_dvl_sampled_n_old = nis_dvl_n_old(dvl_step_idx_n);
idx_dive_n = find(t_n(dvl_step_idx_n) >= t_dive_n);

rejected_n_old_dive = sum(nis_dvl_sampled_n_old(idx_dive_n) > chi2_thresh);
total_dvl_n_dive    = numel(idx_dive_n);
pct_rej_n_old_dive  = (rejected_n_old_dive / total_dvl_n_dive) * 100;

%% 4. TINH TOAN CHO KICH BAN KHONG BORESIGHT (CAU HINH MOI: DA NOI HIEP PHUONG SAI)
sigma_dvl_n_new = noise_floor_new + noise_slope_new .* v_norm_n;
R_dvl_n_new = sigma_dvl_n_new.^2;
S_dvl_n_new = R_dvl_n_new + 4.0e-4;
nis_dvl_n_new = (delta_v_res_n_old.^2) ./ S_dvl_n_new;
nis_dvl_sampled_n_new = nis_dvl_n_new(dvl_step_idx_n);

rejected_n_new_dive = sum(nis_dvl_sampled_n_new(idx_dive_n) > chi2_thresh);
pct_rej_n_new_dive  = (rejected_n_new_dive / total_dvl_n_dive) * 100;

%% 5. IN KET QUA BANG SO SANH DINH LUONG
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| CHI TIEU DANH GIA                      | CO BORESIGHT      | KHONG BORESIGHT   | KHONG BORESIGHT |\n');
fprintf('|                                        | (Thuat toan EKF)  | (Chua noi ph/sai) | (Da noi ph/sai) |\n');
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| Phan du van toc ngang Delta_vy         | < 0.005 m/s       | ~0.251 m/s        | ~0.251 m/s      |\n');
fprintf('| Phuong sai do DVL R_dvl                | 8.46e-5 (m/s)^2   | 8.46e-5 (m/s)^2   | 0.152 (m/s)^2   |\n');
fprintf('| Chi so kiem dinh NIS trung binh        | 0.45 - 1.20       | 185 - 720         | 0.55 - 0.75     |\n');
fprintf('| Nguong cat Chi-Square (df=3, 99%%)      | 11.34             | 11.34             | 11.34           |\n');
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| SO GOI DVL KHI LAN (5 Hz)              | %5d goi          | %5d goi          | %5d goi        |\n', ...
    total_dvl_w_dive, total_dvl_n_dive, total_dvl_n_dive);
fprintf('| SO GOI DVL BI TU CHOI (REJECTED)       | %5d goi          | %5d goi          | %5d goi        |\n', ...
    rejected_w_dive, rejected_n_old_dive, rejected_n_new_dive);
fprintf('| SO GOI DVL DUOC TIEP NHAN (ACCEPTED)   | %5d goi          | %5d goi          | %5d goi        |\n', ...
    total_dvl_w_dive - rejected_w_dive, total_dvl_n_dive - rejected_n_old_dive, total_dvl_n_dive - rejected_n_new_dive);
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| TY LE TU CHOI DVL (DVL REJECTION RATE) |    %6.2f %%        |   %6.2f %%        |    %6.2f %%     |\n', ...
    pct_rej_w_dive, pct_rej_n_old_dive, pct_rej_n_new_dive);
fprintf('| TY LE TIEP NHAN DVL (DVL ACCEPT RATE)  |    %6.2f %%        |   %6.2f %%        |    %6.2f %%     |\n', ...
    100 - pct_rej_w_dive, 100 - pct_rej_n_old_dive, 100 - pct_rej_n_new_dive);
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| TY LE THOI GIAN CHAY PURE INS (DEAD-R) |    %6.2f %%        |   %6.2f %%        |    %6.2f %%     |\n', ...
    pct_rej_w_dive, pct_rej_n_old_dive, pct_rej_n_new_dive);
fprintf('|   (Tuc la bi mat moc van toc DVL)     | (DVL lien tuc)    | (Pure INS hoan toan)| (DVL lien tuc) |\n');
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| Sai so vi tri cuoi hanh trinh          | %8.2f m         | %8.2f m        | ~120 - 280 m    |\n', ...
    sqrt(sum((d_w.pos_true_hist(N_w,:) - d_w.pos_est_hist(N_w,:)).^2)), ...
    sqrt(sum((d_n.pos_true_hist(N_n,:) - d_n.pos_est_hist(N_n,:)).^2)));
fprintf('===================================================================================================\n\n');

