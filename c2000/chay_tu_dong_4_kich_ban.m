%% CHAY_TU_DONG_4_KICH_BAN.M
% =========================================================================
% CHƯƠNG TRÌNH CHẠY TỰ ĐỘNG TUẦN TỰ 04 KỊCH BẢN (KB2 -> KB3 -> KB4 -> KB5)
% Thiết kế phục vụ treo máy chạy liên tục không cần can thiệp:
%   - Chế độ thực thi: run_matlab_c2000_hil_closed_loop(0, 0, 'turbo')
%   - Mỗi kịch bản tự động sinh 1 file .mat độc lập:
%       * ket_qua_kich_ban_2.mat (Biến thiên vận tốc)
%       * ket_qua_kich_ban_3.mat (Cơ động 3D đa tầng độ sâu 20m -> 80m -> 0m)
%       * ket_qua_kich_ban_4.mat (Hải lưu mạnh cắt ngang 0.70 m/s @ 120°)
%       * ket_qua_kich_ban_5.mat (Nhiễu x1.5 & DVL chập chờn mất khóa đáy 5%)
%   - Quy trình chuẩn hoá 100% cả 4 kịch bản (3 Pha):
%       * Pha 1 (0 -> 95s, z = 0m): Calib Boresight & Scale Factor Chữ S mặt nước (4.8 m/s, GNSS RTK lock 100%)
%       * Pha 2 (95 -> 620s, z = 6m): Khóa Boresight & Scale, Calib Từ Kế 2 Cái Búa NỚI RỘNG (d=60m, stem=45m)
%       * Pha 3 (t >= 620s): Lặn ngầm nhiệm vụ chính ĐÚNG TRÒN 5000.00 m (5.00 km) cắt GNSS, bơm sai số hướng +1.20°
%   - Boresight chuẩn cơ khí [1.5°; -2.0°; 3.0°], Scale Factor +1.5% đồng nhất 100%
%   - Sau khi kết thúc cả 4 KB, tự động gọi tong_hop_ket_qua_cac_kich_ban
% =========================================================================

clc; close all;
fprintf('=========================================================================================\n');
fprintf('   CHƯƠNG TRÌNH CHẠY TỰ ĐỘNG TUẦN TỰ 04 KỊCH BẢN MÔ PHỎNG VÒNG KÍN TI C2000 (TURBO)\n');
fprintf('   (P1: Boresight Chữ S mặt nước -> P2: 2 Cái Búa Từ Kế -> P3: Lặn sâu đúng 5.00 km)\n');
fprintf('=========================================================================================\n\n');

project_root = fileparts(mfilename('fullpath'));
if isempty(project_root), project_root = pwd; end
addpath(project_root);
addpath(fullfile(project_root, 'MISSION_PLANNER'));
addpath(fullfile(project_root, 'c2000'));
addpath(fullfile(project_root, 'C2000_ESEKF19'));

scripts = {
    'chay_kich_ban_2', 'Kịch bản 2: Tuần tra sâu biến thiên vận tốc (2.2 -> 3.4 m/s)';
    'chay_kich_ban_3', 'Kịch bản 3: Cơ động 3D đa tầng độ sâu (20m -> 80m -> 0m)';
    'chay_kich_ban_4', 'Kịch bản 4: Hải lưu mạnh cắt ngang (0.70 m/s @ 120°)';
    'chay_kich_ban_5', 'Kịch bản 5: Nhiễu x1.5 & DVL chập chờn 5%'
};

t_total_start = tic;

for idx = 1:size(scripts, 1)
    script_name = scripts{idx, 1};
    script_desc = scripts{idx, 2};
    
    fprintf('\n>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>\n');
    fprintf('  [%d/4] BẮT ĐẦU CHẠY: %s\n', idx, script_desc);
    fprintf('  File thực thi: %s.m\n', script_name);
    fprintf('<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<\n\n');
    
    t_kb_start = tic;
    try
        run(script_name);
        t_kb_dur = toc(t_kb_start);
        fprintf('\n--> [THÀNH CÔNG] Hoàn thành %s trong %.1f giây (%.2f phút)!\n\n', ...
            script_name, t_kb_dur, t_kb_dur / 60.0);
    catch ME
        fprintf('\n--> [LỖI] Xảy ra lỗi khi chạy %s: %s\n', script_name, ME.message);
        fprintf('    Chi tiết lỗi tại file: %s (Dòng %d)\n\n', ME.stack(1).file, ME.stack(1).line);
    end
    
    pause(3); % Nghỉ 3 giây xả đệm cổng COM trước khi sang KB tiếp theo
end

t_total_dur = toc(t_total_start);
fprintf('\n=========================================================================================\n');
fprintf('  HOÀN TẤT TOÀN BỘ 04 KỊCH BẢN! Tổng thời gian chạy: %.1f phút\n', t_total_dur / 60.0);
fprintf('=========================================================================================\n\n');

if exist('tong_hop_ket_qua_cac_kich_ban', 'file')
    tong_hop_ket_qua_cac_kich_ban;
end
