function kiem_tra_toan_dien_2file()
%% KIEM_TRA_TOAN_DIEN_2FILE.M
% Đối chiếu chi tiết 2 file log .mat:
%   - ket_qua_hil_c2000_vong_kin.mat (CÓ Boresight)
%   - ket_qua_hil_c2000_khong_boresight.mat (KHÔNG Boresight)

clc; close all;
fprintf('===================================================================================================\n');
fprintf('                ĐỐI CHIẾU CHI TIẾT 2 FILE LOG HIL C2000 (CÓ BS vs KHÔNG BS)\n');
fprintf('===================================================================================================\n\n');

f_w = 'ket_qua_hil_c2000_vong_kin.mat';
f_n = 'ket_qua_hil_c2000_khong_boresight.mat';

if ~exist(f_w, 'file'), f_w = fullfile('C2000_ESEKF19', f_w); end
if ~exist(f_n, 'file'), f_n = fullfile('C2000_ESEKF19', f_n); end

fprintf('1. Nạp file CÓ Boresight   : %s\n', f_w);
d_w = load(f_w);

fprintf('2. Nạp file KHÔNG Boresight: %s\n\n', f_n);
d_n = load(f_n);

N_w = min([numel(d_w.t), size(d_w.pos_true_hist, 1), size(d_w.pos_est_hist, 1)]);
N_n = min([numel(d_n.t), size(d_n.pos_true_hist, 1), size(d_n.pos_est_hist, 1)]);

t_w = d_w.t(1:N_w);
t_n = d_n.t(1:N_n);

% Sai số vị trí EKF (pos_true - pos_est)
e_pos_w = d_w.pos_true_hist(1:N_w, :) - d_w.pos_est_hist(1:N_w, :);
e_3d_w  = sqrt(sum(e_pos_w.^2, 2));

e_pos_n = d_n.pos_true_hist(1:N_n, :) - d_n.pos_est_hist(1:N_n, :);
e_3d_n  = sqrt(sum(e_pos_n.^2, 2));

% Sai số góc hướng Yaw (Euler true - Euler est)
ssa_deg = @(a) mod(a + 180, 360) - 180;
e_yaw_w = ssa_deg(rad2deg(d_w.euler_true_hist(1:N_w, 3) - d_w.euler_est_hist(1:N_w, 3)));
e_yaw_n = ssa_deg(rad2deg(d_n.euler_true_hist(1:N_n, 3) - d_n.euler_est_hist(1:N_n, 3)));

% Boresight và Scale ước lượng
bs_w = d_w.boresight_est_hist(1:N_w, :);
bs_n = d_n.boresight_est_hist(1:N_n, :);
sc_w = d_w.scale_est_hist(1:N_w);
sc_n = d_n.scale_est_hist(1:N_n);

true_bs = [+1.5, -2.0, +3.0];
if isfield(d_w, 'true_boresight'), true_bs = d_w.true_boresight; end
true_sc = 1.35;
if isfield(d_w, 'true_scale'), true_sc = d_w.true_scale * 100; end

%% IN BẢNG ĐỐI CHIẾU
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| CHỈ SỐ                                | CÓ BORESIGHT (vong_kin)     | KHÔNG BORESIGHT (khong_bs)   |\n');
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| Thời gian kết thúc                    | %8.1f s                 | %8.1f s                  |\n', t_w(end), t_n(end));
fprintf('| Boresight cuối Roll (Thật=%+5.2f°)    | Est=%+6.3f° (Err=%5.3f°) | Est=%+6.3f° (Err=%5.3f°)  |\n', ...
    true_bs(1), bs_w(end,1), abs(bs_w(end,1)-true_bs(1)), bs_n(end,1), abs(bs_n(end,1)-true_bs(1)));
fprintf('| Boresight cuối Pitch(Thật=%+5.2f°)    | Est=%+6.3f° (Err=%5.3f°) | Est=%+6.3f° (Err=%5.3f°)  |\n', ...
    true_bs(2), bs_w(end,2), abs(bs_w(end,2)-true_bs(2)), bs_n(end,2), abs(bs_n(end,2)-true_bs(2)));
fprintf('| Boresight cuối Yaw  (Thật=%+5.2f°)    | Est=%+6.3f° (Err=%5.3f°) | Est=%+6.3f° (Err=%5.3f°)  |\n', ...
    true_bs(3), bs_w(end,3), abs(bs_w(end,3)-true_bs(3)), bs_n(end,3), abs(bs_n(end,3)-true_bs(3)));
fprintf('| Scale Factor DVL    (Thật=%+5.2f%%)    | Est=%+6.3f%% (Err=%5.3f%%) | Est=%+6.3f%% (Err=%5.3f%%)  |\n', ...
    true_sc, sc_w(end), abs(sc_w(end)-true_sc), sc_n(end), abs(sc_n(end)-true_sc));
fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| Sai số vị trí cuối 3D                 | %10.2f mét             | %10.2f mét              |\n', e_3d_w(end), e_3d_n(end));
fprintf('|   - Trục North (e_N)                  | %+10.2f mét             | %+10.2f mét              |\n', e_pos_w(end,1), e_pos_n(end,1));
fprintf('|   - Trục East  (e_E)                  | %+10.2f mét             | %+10.2f mét              |\n', e_pos_w(end,2), e_pos_n(end,2));
fprintf('|   - Trục Down  (e_D)                  | %+10.2f mét             | %+10.2f mét              |\n', e_pos_w(end,3), e_pos_n(end,3));
fprintf('| Sai số góc hướng Yaw cuối             | %+10.3f độ              | %+10.3f độ               |\n', e_yaw_w(end), e_yaw_n(end));
fprintf('| Sai số góc hướng Yaw trung bình khi lặn | %+10.3f độ            | %+10.3f độ               |\n', ...
    mean(abs(e_yaw_w(round(N_w/3):end))), mean(abs(e_yaw_n(round(N_n/3):end))));

% Sai số bám Waypoint của Tàu thật:
wpt = d_w.wpt;
nWpt = numel(wpt.pos.x);
p_end_true_w = d_w.pos_true_hist(N_w, :);
p_end_true_n = d_n.pos_true_hist(N_n, :);
dist_to_final_wp_w = norm(p_end_true_w - [wpt.pos.x(end), wpt.pos.y(end), wpt.pos.z(end)]);
dist_to_final_wp_n = norm(p_end_true_n - [wpt.pos.x(end), wpt.pos.y(end), wpt.pos.z(end)]);

fprintf('---------------------------------------------------------------------------------------------------\n');
fprintf('| Cự ly Tàu thật đến Waypoint cuối WP12 | %10.2f mét (Bám đích)  | %10.2f mét (Lạc đường)  |\n', ...
    dist_to_final_wp_w, dist_to_final_wp_n);
fprintf('---------------------------------------------------------------------------------------------------\n\n');
end

