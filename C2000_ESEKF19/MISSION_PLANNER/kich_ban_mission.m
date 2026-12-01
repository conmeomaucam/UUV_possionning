% =========================================================================
% KỊCH BẢN QUỸ ĐẠO NHIỆM VỤ REMUS 100 (5 PHA HIỆU CHUẨN POP-UP CALIBRATION)
% Tọa độ gốc WGS-84 (WP1):
%   Vĩ độ (Lat0) = 20.720000 deg
%   Kinh độ (Lon0) = 107.090000 deg
% =========================================================================

% Cho phép chuyển đổi linh hoạt giữa Quỹ đạo 5 Pha Pop-up mới và Quỹ đạo cũ
if ~exist('use_legacy_wpt', 'var')
    use_legacy_wpt = false;
end

if use_legacy_wpt
    % ---------------------------------------------------------------------
    % KỊCH BẢN CŨ: 12 Waypoints (chạy nổi z=0 đến t=410s)
    % ---------------------------------------------------------------------
    wpt.pos.x = [    0.0,    0.0,  -30.0,   30.0,   40.0,  -30.0,    0.0,    3.6,   56.9,  -23.0,   -0.8,   14.7 ]; % North (m)
    wpt.pos.y = [    0.0,  120.0,  270.0,  420.0,  180.0,  570.0,  720.0, 1500.4, 2582.1, 2928.6, 4379.2, 6446.6 ]; % East (m)
    wpt.pos.z = [    0.0,    0.0,    0.0,    0.0,    0.0,    0.0,    0.0,   50.0,   50.0,   30.0,   30.0,    0.0 ]; % Down (m)
    wpt.speed = [   3.00,   3.00,   3.00,   3.00,   3.00,   3.00,   3.00,   2.50,   2.50,   1.50,   3.00,   3.50 ]; % Tốc độ (m/s)

    T_final    = 3500.0;
    T_gnss_cut = 410.0;
    fprintf('[KỊCH BẢN] Đã nạp 12 Waypoints cũ (T_gnss_cut = %.1f s).\n', T_gnss_cut);
else
    % ---------------------------------------------------------------------
    % KỊCH BẢN 5 PHA POP-UP:
    % Pha 1: Lặn khởi tạo xuống 6m (0 -> 25s, v = 2.0 m/s)
    % Pha 2: Calib Từ Kế 2 Cái Búa nới rộng ở z = 6.0m cố định (25 -> 510s, d=60m, stem=45m, đỉnh 165m)
    % Pha 3: Trồi nổi lên mặt nước (Pop-up z = 0m, 510 -> 535s)
    % Pha 4: Calib Boresight Chữ S / Zigzag 4.8 m/s trên mặt nước (535 -> 625s, GNSS RTK lock 100%)
    % Pha 5: Lặn ngầm nhiệm vụ chính đúng tròn 5000.00 m (5.00 km) đến đích nổi 0m (t >= 625s)
    % ---------------------------------------------------------------------
    [wpt, mission_info] = tao_quy_dao_5_pha_popup('d_hammer', 60.0, 'w_stem', 45.0, 'z_mag', 6.0, 'v_mag', 2.2, 'v_boresight', 4.8, 'include_deep_mission', true);
    
    T_final    = 3500.0; % Trần thời gian tối đa (350,001 bước @ 100Hz, tàu chạm đích tự động dừng tại ~2350s)
    T_gnss_cut = mission_info.t_main_dive; % Cắt GNSS khi bắt đầu lặn nhiệm vụ chính 5.0 km (625.0 s)
    
    fprintf('[KỊCH BẢN] Đã nạp thành công %d Waypoints Pop-up Calibration (2 Cái Búa z=6m -> Pop-up -> Boresight Chữ S -> Tuần tra sâu 5.0 km).\n', length(wpt.pos.x));
    fprintf('          - Tổng cự ly hành trình : %.2f km (Chặng lặn sâu đúng 5.00 km đến đích nổi 0m)\n', mission_info.total_dist_est / 1000);
    fprintf('          - Mốc thời gian các Pha : P1 Lặn 6m (0-25s), P2 Từ Kế 2 Cái Búa (25-510s), P3 Trồi nổi (510-535s), P4 Boresight Chữ S (535-625s), P5 Lặn sâu 5.0 km (625s+)\n');
    fprintf('          - Thời điểm cắt GNSS lặn: %.1f s (GNSS RTK lock 100%% trong suốt Pha 4 để chốt Boresight & Scale)\n', T_gnss_cut);
end

% Tọa độ địa lý gốc WGS-84
lat_origin_deg = 20.720000;
lon_origin_deg = 107.090000;
lat_rad        = deg2rad(lat_origin_deg);
