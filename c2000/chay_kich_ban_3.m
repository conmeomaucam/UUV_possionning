%% CHAY_KICH_BAN_3.M
% =========================================================================
% KỊCH BẢN 3: CƠ ĐỘNG KHÔNG GIAN 3D ĐA TẦNG ĐỘ SÂU (20m -> 80m -> 0m)
% Quy trình hiệu chuẩn và nhiệm vụ chuẩn hóa:
%   - Pha 1 (0 -> 95s, z = 0.0m mặt nước):
%       Cơ động Chữ S / Zigzag tốc độ cao v = 4.8 m/s với 100% GNSS RTK lock.
%       Hiệu chuẩn và chốt cứng Boresight 3 trục [Roll, Pitch, Yaw] và Scale Factor DVL!
%   - Pha 2 (95 -> 620s, z = 6.0m ngầm cố định):
%       Khóa Boresight & Scale (cfg(21) = 1).
%       Quỹ đạo 2 Cái Búa NỚI RỘNG (d=60m, stem=45m, đỉnh 165m) quét 4 hướng la bàn calib Từ kế.
%   - Pha 3 (t >= 620s):
%       Lặn ngầm nhiệm vụ chính ĐÚNG TRÒN 5000.00 m (5.00 km) đến đích nổi z = 0m.
%       Cơ động 3D dạt ngang và thay đổi độ sâu liên tục đa tầng:
%         z: 20m -> 65m -> 40m -> 80m -> 50m -> 30m -> nổi đích 0m
%         x: 50m -> -60m -> 70m -> -50m -> 40m -> -20m -> đích 0m
%       Cắt GNSS vĩnh viễn, bơm sai số hướng khi lặn +1.20°.
%       Hải lưu Vc = 0.50 m/s @ 140°, vận tốc biến thiên 2.8 -> 3.5 m/s.
%   - Chế độ thực thi: Phần cứng TI C2000 thật (COM17 @ 921600 bps) - TURBO (2.09x)
% =========================================================================

clear; clc; close all;
project_root = fileparts(mfilename('fullpath'));
if isempty(project_root), project_root = pwd; end
addpath(project_root);
addpath(fullfile(project_root, 'MISSION_PLANNER'));
addpath(fullfile(project_root, 'c2000'));
addpath(fullfile(project_root, 'C2000_ESEKF19'));

fprintf('===================================================================\n');
fprintf('  KHỞI ĐỘNG KIỂM THỬ HIL C2000 - KỊCH BẢN 3: CƠ ĐỘNG 3D ĐA TẦNG ĐỘ SÂU\n');
fprintf('  (P1: Boresight Chữ S mặt nước -> P2: 2 Cái Búa Từ Kế -> P3: Lặn sâu 3D 5.00 km)\n');
fprintf('===================================================================\n');

% Cấu hình các Waypoint tuần tra sâu đa tầng độ sâu (Pha 3)
deep_x = [  50.0;  -60.0;   70.0;  -50.0;   40.0;  -20.0];
deep_y = [1500.0; 2300.0; 3100.0; 3800.0; 4400.0; 5000.0];
deep_z = [  20.0;   65.0;   40.0;   80.0;   50.0;   30.0];
deep_s = [  2.80;   3.20;   3.00;   3.40;   2.90;   3.50];
end_x  = 0.0;

[wpt, mission_info] = tao_quy_dao_5_pha_popup( ...
    'd_hammer', 60.0, ...
    'w_stem',   45.0, ...
    'z_mag',    6.0, ...
    'v_mag',    2.4, ...
    'v_boresight', 4.8, ...
    'include_deep_mission', true, ...
    'deep_x', deep_x, ...
    'deep_y', deep_y, ...
    'deep_z', deep_z, ...
    'deep_s', deep_s, ...
    'end_x',  end_x);

custom_cfg = struct();
custom_cfg.wpt            = wpt;
custom_cfg.mission_info   = mission_info;
custom_cfg.save_file      = fullfile(project_root, 'ket_qua_kich_ban_3.mat');
custom_cfg.sim_time       = 3500.0;
custom_cfg.T_final        = 3500.0;
custom_cfg.true_boresight = deg2rad([1.5; -2.0; 3.0]);
custom_cfg.true_scale     = 0.015;
custom_cfg.Vc_init        = 0.50;
custom_cfg.betaVc_deg     = 140.0;
custom_cfg.read_timeout_ms = 250;

fprintf('  - File lưu dữ liệu    : %s\n', custom_cfg.save_file);
fprintf('  - Tổng số Waypoints   : %d Waypoints\n', length(wpt.pos.x));
fprintf('  - Chặng Calib ban đầu : P1 Boresight Chữ S (0-95s) + P2 Hai Cái Búa Từ kế (95-620s)\n');
fprintf('  - Cự ly lặn ngầm sâu  : %.2f m (Đúng chuẩn 5.00 km)\n', mission_info.dist_deep_m);
fprintf('  - Profile độ sâu      : 20m -> 65m -> 40m -> 80m -> 50m -> 30m -> 0m\n');
fprintf('  - Lệch hướng khi lặn  : +1.20 deg\n');
fprintf('  - Bắt đầu mô phỏng Closed-Loop HIL Turbo...\n\n');

res = run_matlab_c2000_hil_closed_loop(0, 0, 'turbo', custom_cfg);

% Tự động phân tích và vẽ đồ thị 3 trục, vận tốc, độ sâu và biên 3-sigma
if exist('phan_tich_va_ve_do_thi_kich_ban', 'file')
    phan_tich_va_ve_do_thi_kich_ban(custom_cfg.save_file);
end
