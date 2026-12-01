function [wpt, mission_info] = tao_quy_dao_5_pha_popup(varargin)
%% TAO_QUY_DAO_5_PHA_POPUP
% Sinh quỹ đạo hiệu chuẩn cảm biến tối ưu kết hợp tuần tra ngầm sâu (Timeout = 3500s):
%   - Pha 1: Calib Boresight 3 Trục & Scale Factor trên mặt nước (z = 0.0m, 0 -> 95s):
%            Cơ động Zigzag / Chữ S biên độ lớn ở tốc độ cao v = 4.8 m/s với 100% GNSS RTK lock.
%            Bẻ lái mạnh sang trái North +50m rồi sang phải North -50m tạo v_sway = +/-0.6 m/s
%            và tốc độ góc roll/yaw rate r, kích thích toàn diện 3 góc Boresight [Roll, Pitch, Yaw]
%            và Scale Factor hội tụ chuẩn xác <= 0.05° ngay trong 95s đầu trước khi lặn!
%   - Pha 2: Lặn xuống z = 6.0m & Calib Từ Kế 2 Cái Búa NỚI RỘNG THOẢI MÁI (95 -> 620s):
%            Khóa cứng Boresight đã calib chuẩn (cfg(21) = 1).
%            Kích thước búa nới rộng: d = 60.0m, cán búa rộng 45.0m, đỉnh búa dài 165.0m.
%            Remus 100 quay vòng thoải mái loại bỏ 100% hiện tượng văng cua / orbiting.
%            Tàu lặn xuống 6m quét trọn vẹn 4 hướng la bàn (0°, 90°, 180°, 270°) để calib từ kế.
%   - Pha 3: Lặn ngầm nhiệm vụ chính đúng tròn 5000.00 m (5.00 km) (t >= 620s -> ~2350s < 3500s):
%            CẮT GNSS HOÀN TOÀN, KHÓA BORESIGHT, BƠM SAI SỐ HƯỚNG KHI LẶN +1.20°.
%            Tuần tra sâu theo từng kịch bản và kết thúc nổi ở vạch đích z = 0.0m.

p = inputParser;
addParameter(p, 'd_hammer', 60.0, @isnumeric);              % Kích thước cạnh d nới rộng của cái búa (m)
addParameter(p, 'w_stem', 45.0, @isnumeric);                % Bề rộng cán búa (m)
addParameter(p, 'z_mag', 6.0, @isnumeric);                  % Độ sâu cố định calib từ kế (m)
addParameter(p, 'v_mag', 2.4, @isnumeric);                  % Vận tốc chạy calib từ kế (m/s)
addParameter(p, 'v_boresight', 4.8, @isnumeric);            % Vận tốc calib Boresight (m/s)
addParameter(p, 'include_deep_mission', true, @islogical);   % Nối tiếp hành trình tuần tra sâu 5.0 km
addParameter(p, 'deep_x', [], @isnumeric);                  % Waypoint trung gian trục X cho Pha 3 (m)
addParameter(p, 'deep_y', [], @isnumeric);                  % Waypoint trung gian trục Y cho Pha 3 (m)
addParameter(p, 'deep_z', [], @isnumeric);                  % Waypoint trung gian trục Z cho Pha 3 (m)
addParameter(p, 'deep_s', [], @isnumeric);                  % Vận tốc trung gian cho Pha 3 (m/s)
addParameter(p, 'end_x', 40.0, @isnumeric);                 % Tọa độ X vạch đích cuối cùng (m)
parse(p, varargin{:});

d       = p.Results.d_hammer;
w_stem  = p.Results.w_stem;
z_m     = p.Results.z_mag;
v_m     = p.Results.v_mag;
v_bs    = p.Results.v_boresight;
inc_dp  = p.Results.include_deep_mission;

%% 1. TỌA ĐỘ VÀ VẬN TỐC TỪNG PHA
wx = [];
wy = [];
wz = [];
ws = [];
phase_id = [];

% -------------------------------------------------------------------------
% PHA 1: CALIB BORESIGHT DVL & SCALE FACTOR TRÊN MẶT NƯỚC (z = 0.0m)
% Cơ động Chữ S / Zigzag mạnh ở 4.8 m/s với GNSS RTK lock 100% (1.5cm, COG 0.075° RMS).
% Lượn trái North +50m rồi ngoặt phải North -50m tạo v_sway = +/-0.6 m/s & yaw rate r,
% kích hoạt đầy đủ quan sát cho cả Roll, Pitch, Yaw Boresight <= 0.05° trước khi lặn!
% -------------------------------------------------------------------------
% WP 1: Xuất phát tại mặt nước [0, 0, 0], align tĩnh 3s đầu
wx = [wx; 0.0];   wy = [wy; 0.0];   wz = [wz; 0.0]; ws = [ws; 2.5];  phase_id = [phase_id; 1];

% WP 2: Tăng tốc chạy thẳng trên mặt nước lên 4.0 m/s dọc hướng Đông
wx = [wx; 0.0];   wy = [wy; 60.0];  wz = [wz; 0.0]; ws = [ws; 4.0];  phase_id = [phase_id; 1];

% WP 3: Bẻ lái mạnh sang trái North +50m ở v = 4.8 m/s (kích thích v_sway < -0.5 m/s, r > 0, heel roll)
wx = [wx; 50.0];  wy = [wy; 140.0]; wz = [wz; 0.0]; ws = [ws; v_bs]; phase_id = [phase_id; 1];

% WP 4: Ngoặt lái mạnh sang phải North -50m ở v = 4.8 m/s (kích thích v_sway > +0.5 m/s, r < 0, opposite roll)
wx = [wx; -50.0]; wy = [wy; 240.0]; wz = [wz; 0.0]; ws = [ws; v_bs]; phase_id = [phase_id; 1];

% WP 5: Trả lái về đường tâm North = 0m, chạy thẳng ổn định chốt Boresight & Scale
wx = [wx; 0.0];   wy = [wy; 330.0]; wz = [wz; 0.0]; ws = [ws; 3.5];  phase_id = [phase_id; 1];

% -------------------------------------------------------------------------
% PHA 2: LẶN XUỐNG z = 6.0m VÀ QUỸ ĐẠO CALIB TỪ KẾ 2 CÁI BÚA (NỚI RỘNG THOẢI MÁI)
% Lúc này Boresight DVL & Scale đã được hiệu chuẩn hoàn hảo ở Pha 1.
% Khóa hiệu chuẩn Boresight (cfg(21) = 1).
% Cạnh búa d = 60m, bề rộng cán w_stem = 45m (> đường kính quay 30m của Remus 100),
% đỉnh búa rộng 165m. Tàu bám cua cực kỳ êm ái, quét đủ 4 hướng 0°, 90°, 180°, 270°.
% -------------------------------------------------------------------------
% WP 6: Chúc mũi lặn xuống tầng calib từ kế z = 6.0m
y_p2_dive = 380.0;
wx = [wx; 0.0]; wy = [wy; y_p2_dive]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% --- CÁI BÚA 1 (Hammer 1 - Nới rộng) ---
y_base1 = 430.0;
% WP 7: Vào chân cán búa 1
wx = [wx; 0.0]; wy = [wy; y_base1]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 8: Cán búa 1 đi thẳng lên North (hướng 0° Bắc, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base1]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 9: Mở rộng sang trái tai búa 1 (hướng 270° Tây, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base1 - d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 10: Đi lên cạnh trái đầu búa 1 (hướng 0° Bắc, dài d = 60m)
wx = [wx; 2*d]; wy = [wy; y_base1 - d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 11: ĐỈNH ĐẦU BÚA 1 QUÉT NGANG SANG PHẢI (hướng 90° Đông, dài 2*d + w_stem = 165m)
wx = [wx; 2*d]; wy = [wy; y_base1 + w_stem + d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 12: Đi xuống cạnh phải đầu búa 1 (hướng 180° Nam, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base1 + w_stem + d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 13: Thu hẹp về cán búa 1 bên phải (hướng 270° Tây, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base1 + w_stem]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 14: Đi xuống cán búa 1 về đáy (hướng 180° Nam, dài d = 60m)
wx = [wx; 0.0]; wy = [wy; y_base1 + w_stem]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% --- ĐOẠN ĐÁY NỐI SANG BÚA 2 ---
y_base2 = y_base1 + w_stem + 60.0; % = 430 + 45 + 60 = 535m
% WP 15: Chạy ngang đáy sang chân búa 2 (hướng 90° Đông, dài 60m)
wx = [wx; 0.0]; wy = [wy; y_base2]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% --- CÁI BÚA 2 (Hammer 2 - Nới rộng) ---
% WP 16: Cán búa 2 đi thẳng lên North (hướng 0° Bắc, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base2]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 17: Mở rộng sang trái tai búa 2 (hướng 270° Tây, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base2 - d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 18: Đi lên cạnh trái đầu búa 2 (hướng 0° Bắc, dài d = 60m)
wx = [wx; 2*d]; wy = [wy; y_base2 - d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 19: ĐỈNH ĐẦU BÚA 2 QUÉT NGANG SANG PHẢI (hướng 90° Đông, dài 165m)
wx = [wx; 2*d]; wy = [wy; y_base2 + w_stem + d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 20: Đi xuống cạnh phải đầu búa 2 (hướng 180° Nam, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base2 + w_stem + d]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 21: Thu hẹp về cán búa 2 bên phải (hướng 270° Tây, dài d = 60m)
wx = [wx; d];   wy = [wy; y_base2 + w_stem]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 22: Đi xuống cán búa 2 về đáy (hướng 180° Nam, dài d = 60m)
wx = [wx; 0.0]; wy = [wy; y_base2 + w_stem]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% WP 23: Thoát đáy búa 2 (hướng 90° Đông, dài 50m)
y_exit_p2 = y_base2 + w_stem + 50.0; % = 535 + 45 + 50 = 630m
wx = [wx; 0.0]; wy = [wy; y_exit_p2]; wz = [wz; z_m]; ws = [ws; v_m]; phase_id = [phase_id; 2];

% -------------------------------------------------------------------------
% PHA 3: LẶN NHIỆM VỤ CHÍNH (ĐÚNG TRÒN 5000.00 m TỪ ĐIỂM LẶN ĐẾN ĐÍCH NỔI z = 0m)
% -------------------------------------------------------------------------
if inc_dp
    % WP 24: Chúc mũi lặn xuống 15m
    y_dive15 = y_exit_p2 + 55.0; % = 685m
    wx = [wx; 10.0]; wy = [wy; y_dive15]; wz = [wz; 15.0]; ws = [ws; 3.2]; phase_id = [phase_id; 3];

    % Các Waypoint tuần tra sâu:
    if ~isempty(p.Results.deep_x)
        deep_x_intermediate = p.Results.deep_x(:);
        deep_y_intermediate = p.Results.deep_y(:);
        deep_z_intermediate = p.Results.deep_z(:);
        deep_s_intermediate = p.Results.deep_s(:);
    else
        deep_x_intermediate = [20.0;    30.0;    25.0;    35.0];
        deep_y_intermediate = [1600.0;  2600.0;  3500.0;  4500.0];
        deep_z_intermediate = [50.0;    50.0;    30.0;    30.0];
        deep_s_intermediate = [3.30;    3.30;    3.00;    3.40];
    end
    end_x_target = p.Results.end_x;

    % Tính cự ly các đoạn trung gian:
    p_prev = [0.0; y_exit_p2; z_m]; % Điểm bắt đầu lặn nhiệm vụ chính
    p_wp24 = [10.0; y_dive15; 15.0];
    dist_accum = norm(p_wp24 - p_prev);
    
    p_last = p_wp24;
    for idx_seg = 1:length(deep_x_intermediate)
        p_next = [deep_x_intermediate(idx_seg); deep_y_intermediate(idx_seg); deep_z_intermediate(idx_seg)];
        dist_accum = dist_accum + norm(p_next - p_last);
        p_last = p_next;
    end
    
    % Đoạn cuối: từ p_last lên đích mặt nước [end_x_target; y_end; 0.0]
    rem_dist = 5000.00 - dist_accum;
    dx_last  = end_x_target - p_last(1);
    dz_last  = 0.0  - p_last(3);
    dy_last  = sqrt(rem_dist^2 - dx_last^2 - dz_last^2);
    y_end    = p_last(2) + dy_last;

    deep_x = [deep_x_intermediate; end_x_target];
    deep_y = [deep_y_intermediate; y_end];
    deep_z = [deep_z_intermediate; 0.0];
    deep_s = [deep_s_intermediate; 3.50];

    wx = [wx; deep_x];
    wy = [wy; deep_y];
    wz = [wz; deep_z];
    ws = [ws; deep_s];
    phase_id = [phase_id; repmat(3, length(deep_x), 1)];
end

%% 2. ĐÓNG GÓI CẤU TRÚC WPT VÀ THÔNG TIN NHIỆM VỤ
wpt = struct();
wpt.pos.x = wx;
wpt.pos.y = wy;
wpt.pos.z = wz;
wpt.speed = ws;

mission_info = struct();
mission_info.phase_id       = phase_id;
mission_info.t_phase1_end   = 95.0;   % s (Kết thúc Calib Boresight chữ S ở 4.8 m/s trên mặt nước)
mission_info.t_phase2_end   = 620.0;  % s (Kết thúc 2 cái búa calib từ kế ở z=6m nới rộng)
mission_info.t_main_dive    = 620.0;  % s (Bắt đầu lặn nhiệm vụ chính 5.0 km)
mission_info.t_gnss_popup   = 0.0;    % s (GNSS lock ngay từ đầu trên mặt nước)
mission_info.z_cut_thresh   = 0.50;   % m (Ngưỡng lút ăng-ten)
mission_info.n_waypoints    = length(wx);
mission_info.total_dist_est = sum(sqrt(diff(wx).^2 + diff(wy).^2 + diff(wz).^2));
mission_info.dist_deep_m    = 5000.00;

end
