%% BUILD_C2000_CODEGEN.M
% Script tự động gọi MATLAB Coder để dịch TOÀN BỘ hệ thống thuật toán ES-EKF
% trong thư mục algo/ sang:
%   1. Mã nguồn C chuẩn C99 (thư viện tĩnh .c/.h) tại C2000_ESEKF19/codegen_src/
%      để nạp trực tiếp vào Code Composer Studio (CCS) cho DSP TI C2000 (TMS320F28379D).
%   2. File thực thi nhị phân MEX (esekf19_c2000_mex) để chạy kiểm thử vòng kín
%      HIL/SIL tốc độ cao trực tiếp trên PC MATLAB.
%
% Bộ API C xuất ra bao gồm trọn gói 4 hàm:
%   1. esekf19_align  : Thuật toán căn chỉnh tĩnh (Leveling 2s + Từ kế/GNSS)
%   2. esekf19_init   : Khởi tạo trạng thái danh định, ma trận P0 (19x19) và Q (19x19)
%   3. gravity_fossen : Mô hình tính trọng lực WGS-84 Somigliana theo độ sâu z
%   4. esekf19_step   : Lõi lọc 100 Hz (Dự đoán INS + Cập nhật đo đạc + Bơm sai số + Reset Lie)

clc; clear;
fprintf('===================================================================\n');
fprintf('  BẮT ĐẦU SINH MÃ NGUỒN C TRỌN GÓI CHO BỘ THUẬT TOÁN ALGO -> TI C2000\n');
fprintf('===================================================================\n');

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
root_dir   = fileparts(script_dir);
output_dir = fullfile(script_dir, 'codegen_src');
target_types_file = fullfile(output_dir, 'rtwtypes.h');
target_types = fileread(target_types_file);

addpath(fullfile(root_dir, 'algo'));

% 1. Cấu hình MATLAB Coder cho thư viện C99 nhúng trên TI C2000
cfg = coder.config('lib');
cfg.TargetLang = 'C';
cfg.TargetLangStandard = 'C99 (ISO)';
cfg.GenCodeOnly = true;                    % Chỉ sinh mã .c/.h cho CCS C2000
cfg.GenerateReport = true;                 % Xuất báo cáo HTML
cfg.SupportNonFinite = false;              % Tắt NaN/Inf tối ưu hóa tuyệt đối cho CPU C2000
cfg.EnableDynamicMemoryAllocation = false; % Tuyệt đối không dùng malloc/calloc
cfg.RowMajor = false;                      % Column-major chuẩn MATLAB/Fortran
cfg.InstructionSetExtensions = 'None';     % Tắt SIMD x86 (emmintrin.h) để tương thích 100% trình dịch TI C2000 (cl2000)
cfg.EnableOpenMP = false;

% -------------------------------------------------------------------------
% 2. Định nghĩa Type Specification cho 4 hàm chính
% -------------------------------------------------------------------------

% (A) Tham số cho: esekf19_align
% [align_state, is_done, state_init, P_init, Q_init] = esekf19_align(align_state, imu_meas, mag_meas, gnss_meas, depth_meas, flags, cfg, noise_cfg)
t_align_state = coder.typeof(double(0), [11, 1],  [false, false]);
t_imu_meas    = coder.typeof(double(0), [6, 1],   [false, false]);
t_mag_meas    = coder.typeof(double(0), [3, 1],   [false, false]);
t_gnss_meas   = coder.typeof(double(0), [7, 1],   [false, false]);
t_depth_meas  = double(0);
t_flags       = coder.typeof(double(0), [4, 1],   [false, false]);
t_cfg         = coder.typeof(double(0), [23, 1],  [false, false]);
t_noise_cfg   = coder.typeof(double(0), [8, 1],   [false, false]);

args_align = {t_align_state, t_imu_meas, t_mag_meas, t_gnss_meas, t_depth_meas, t_flags, t_cfg, t_noise_cfg};

% (B) Tham số cho: esekf19_init
% [x, P, Q] = esekf19_init(initial_rpy, gravity, noise_cfg)
t_rpy     = coder.typeof(double(0), [3, 1], [false, false]);
t_gravity = double(0);
args_init = {t_rpy, t_gravity, t_noise_cfg};

% (C) Tham số cho: gravity_fossen
% [g, g_ned, dg_dz] = gravity_fossen(latitude, depth, is_degree)
t_lat   = double(0);
t_depth = double(0);
t_deg   = false;
args_gravity = {t_lat, t_depth, t_deg};

% (D) Tham số cho: esekf19_step
% [state, covariance, update_status, nis] = esekf19_step(state, covariance, process_noise, gyro_meas, accel_meas, gnss_meas, depth_meas, dvl_meas, flags, cfg, mag_meas)
t_state     = coder.typeof(double(0), [20, 1],  [false, false]);
t_cov       = coder.typeof(double(0), [19, 19], [false, false]);
t_Q         = coder.typeof(double(0), [19, 19], [false, false]);
t_gyro      = coder.typeof(double(0), [3, 1],   [false, false]);
t_accel     = coder.typeof(double(0), [3, 1],   [false, false]);
t_dvl       = coder.typeof(double(0), [3, 1],   [false, false]);

args_step = {t_state, t_cov, t_Q, t_gyro, t_accel, t_gnss_meas, t_depth_meas, t_dvl, t_flags, t_cfg, t_mag_meas};

% -------------------------------------------------------------------------
% 3. Thực thi sinh mã nguồn C99 trọn gói cả 4 hàm cho CCS TI C2000
% -------------------------------------------------------------------------
fprintf('[1/2] Đang gọi codegen dịch TRỌN GÓI 4 hàm sang C99 Library (codegen_src)...\n');
try
codegen('-config', cfg, ...
    'esekf19_align',  '-args', args_align,   '-nargout', 5, ...
    'esekf19_init',   '-args', args_init,    '-nargout', 3, ...
    'gravity_fossen', '-args', args_gravity, '-nargout', 3, ...
    'esekf19_step',   '-args', args_step,    '-nargout', 4, ...
    '-d', output_dir, '-report');
catch generation_error
    fid = fopen(target_types_file, 'w');
    if fid >= 0
        fwrite(fid, target_types, 'char');
        fclose(fid);
    end
    rethrow(generation_error);
end

% Retain the target-specific types, including the C28x float mapping.
fid = fopen(target_types_file, 'w');
assert(fid >= 0, 'Cannot restore target rtwtypes.h');
fwrite(fid, target_types, 'char');
fclose(fid);

% The C2000 build maps generated double to float. MATLAB Coder's double
% norm floor underflows in float and makes zero vectors produce NaN.
norm_file = fullfile(output_dir, 'norm.c');
norm_source = fileread(norm_file);
norm_source = strrep(norm_source, '3.3121686421112381E-170', 'ESEKF_NORM_SCALE_FLOOR');
norm_define = sprintf(['#include <math.h>\n\n#if defined(__TMS320C28XX__)\n' ...
    '#define ESEKF_NORM_SCALE_FLOOR 1e-30f\n#else\n' ...
    '#define ESEKF_NORM_SCALE_FLOOR 3.3121686421112381E-170\n#endif']);
norm_source = strrep(norm_source, '#include <math.h>', norm_define);
fid = fopen(norm_file, 'w');
assert(fid >= 0, 'Cannot update generated norm.c');
fwrite(fid, norm_source, 'char');
fclose(fid);

% CCS uses its own source directory. Keep its target-specific types file.
ccs_codegen_dir = fullfile(root_dir, 'c2000', 'cpu2_esekf', 'codegen_src');
if exist(ccs_codegen_dir, 'dir')
    generated_files = [dir(fullfile(output_dir, '*.c')); dir(fullfile(output_dir, '*.h'))];
    for k = 1:numel(generated_files)
        name = generated_files(k).name;
        if ~strcmp(name, 'rtwtypes.h')
            copyfile(fullfile(output_dir, name), fullfile(ccs_codegen_dir, name), 'f');
        end
    end
end

fprintf('  -> Sinh thư viện C99 thành công tại: %s\n', output_dir);

% -------------------------------------------------------------------------
% 4. Biên dịch thêm bản MEX (esekf19_c2000_mex) để chạy kiểm thử vòng kín HIL/SIL trên PC
% -------------------------------------------------------------------------
try
    fprintf('[2/2] Đang biên dịch bản thực thi C-MEX (esekf19_c2000_mex) để chạy HIL/SIL tốc độ cao...\n');
    cfg_mex = coder.config('mex');
    cfg_mex.SupportNonFinite = false;
    cfg_mex.EnableDynamicMemoryAllocation = false;
    mex_out_file = fullfile(script_dir, 'esekf19_c2000_mex');
    codegen('-config', cfg_mex, ...
        'esekf19_align',  '-args', args_align,   '-nargout', 5, ...
        'esekf19_init',   '-args', args_init,    '-nargout', 3, ...
        'gravity_fossen', '-args', args_gravity, '-nargout', 3, ...
        'esekf19_step',   '-args', args_step,    '-nargout', 4, ...
        '-o', mex_out_file);
    fprintf('  -> Biên dịch C-MEX thành công: %s.%s\n', mex_out_file, mexext);
catch ME
    fprintf('  [Lưu ý] Không tạo được MEX tự động (%s), hệ thống sẽ tự động dùng fallback.\n', ME.message);
end

fprintf('\n>>> SINH MÃ HOÀN TẤT THÀNH CÔNG 100%%! <<<\n');
fprintf('1. Mã nguồn C99 cho TI C2000 : %s\n', output_dir);
fprintf('2. Báo cáo HTML MATLAB Coder : %s\\html\\index.html\n', output_dir);
fprintf('3. Chạy kiểm thử vòng kín HIL: run(''C2000_ESEKF19/run_matlab_c2000_hil_closed_loop.m'')\n');
fprintf('4. Chạy nghiệm thu 5 kịch bản: run(''C2000_ESEKF19/run_5_mission_scenarios.m'')\n');
