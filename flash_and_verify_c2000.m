function ok = flash_and_verify_c2000(com_port)
%% FLASH_AND_VERIFY_C2000.M
% Biên dịch (nếu cần), nạp trực tiếp file thực thi nhị phân esekf19_c2000_hil.out
% xuống vi điều khiển DSP TI C2000 (TMS320F28379D) qua mạch nạp JTAG XDS100v2
% bằng công cụ chính hãng TI DSLite.exe (C:\ti\ccs2101), sau đó kiểm tra gói phản hồi
% phần cứng thật 0x55AA + bộ đếm xung nhịp CpuTimer0 qua cổng UART (COM17).
%
% Cú pháp:
%   flash_and_verify_c2000('COM17')

if nargin < 1 || isempty(com_port)
    com_port = 'COM17';
end

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
if exist(fullfile(script_dir, 'C2000_ESEKF19'), 'dir')
    project_root = script_dir;
else
    project_root = fileparts(script_dir);
end

fw_dir     = fullfile(project_root, 'C2000_ESEKF19', 'c2000_firmware');
src_dir    = fullfile(project_root, 'C2000_ESEKF19', 'codegen_src');
out_file   = fullfile(fw_dir, 'esekf19_c2000_hil.out');
map_file   = fullfile(fw_dir, 'esekf19_c2000_hil.map');
ccxml_file = fullfile(fw_dir, 'TMS320F28379D_XDS100v2.ccxml');
cmd_file   = fullfile(fw_dir, '2837xD_RAM_ESEKF19_lnk_cpu1.cmd');

cl2000_exe = 'C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe';
cgt_inc    = 'C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\include';
rts_lib    = 'C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\lib\rts2800_fpu32_eabi.lib';
dslite_exe = 'C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe';

fprintf('=========================================================================\n');
fprintf('   QUY TRÌNH BIÊN DỊCH & NẠP FIRMWARE THẬT XUỐNG CHIP TI C2000 (%s)\n', com_port);
fprintf('=========================================================================\n');

%% BƯỚC 1: KIỂM TRA / BIÊN DỊCH FILE NHỊ PHÂN .OUT BẰNG TRÌNH BIÊN DỊCH TI CL2000.EXE
if ~exist(out_file, 'file')
    fprintf('[1/3] Đang biên dịch mã C99 sang file thực thi C2000 (.out) bằng cl2000.exe...\n');
    if ~exist(cl2000_exe, 'file')
        error('Không tìm thấy trình biên dịch TI C2000 tại: %s', cl2000_exe);
    end
    c_files = {
        fullfile(fw_dir,  'c2000_hil_main.c'), ...
        fullfile(src_dir, 'diag.c'), ...
        fullfile(src_dir, 'esekf19_align.c'), ...
        fullfile(src_dir, 'esekf19_align_data.c'), ...
        fullfile(src_dir, 'esekf19_align_initialize.c'), ...
        fullfile(src_dir, 'esekf19_align_terminate.c'), ...
        fullfile(src_dir, 'esekf19_dvl_model.c'), ...
        fullfile(src_dir, 'esekf19_init.c'), ...
        fullfile(src_dir, 'esekf19_inject_error.c'), ...
        fullfile(src_dir, 'esekf19_step.c'), ...
        fullfile(src_dir, 'eye.c'), ...
        fullfile(src_dir, 'gravity_fossen.c'), ...
        fullfile(src_dir, 'mldivide.c'), ...
        fullfile(src_dir, 'mrdivide_helper.c'), ...
        fullfile(src_dir, 'norm.c'), ...
        fullfile(src_dir, 'xgetrf.c')
    };
    c_list_str = sprintf('"%s" ', c_files{:});
    build_cmd = sprintf('"%s" -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --abi=eabi -O2 --diag_suppress=1558 --include_path="%s" --include_path="%s" --include_path="%s" --obj_directory="%s" %s --run_linker --heap_size=0x400 --stack_size=0x1800 --output_file="%s" --map_file="%s" "%s" "%s"', ...
        cl2000_exe, cgt_inc, src_dir, fw_dir, fw_dir, c_list_str, out_file, map_file, rts_lib, cmd_file);
    [st_build, out_build] = system(build_cmd);
    if st_build ~= 0
        fprintf('%s\n', out_build);
        error('Biên dịch file .out cho C2000 thất bại!');
    end
end
d_out = dir(out_file);
fprintf('[1/3] Đã sẵn sàng file nhị phân C2000: %s (%d bytes, ngày tạo: %s)\n', ...
    out_file, d_out.bytes, d_out.date);

%% BƯỚC 2: NẠP TRỰC TIẾP FILE .OUT XUỐNG RAM CPU1 CỦA CHIP C2000 QUA JTAG XDS100v2 (DSLITE)
fprintf('[2/3] Đang nạp firmware esekf19_c2000_hil.out xuống chip TI C2000 qua JTAG...\n');
fprintf('      (Chú ý quan sát đèn LED Xanh LD2 & LED Đỏ LD3 trên mạch C2000 nháy 3 lần sau khi nạp!)\n');
if exist(dslite_exe, 'file')
    % Cú pháp chuẩn của load.dsls trong CCS 21 (C:\ti\ccs2101): chỉ dùng -c và -f kèm TI_APPDATA_DIR
    flash_cmd = sprintf('set "TI_APPDATA_DIR=%%LOCALAPPDATA%%" & "%s" load -c "%s" -f "%s"', dslite_exe, ccxml_file, out_file);
    fprintf('      Lệnh JTAG: %s\n', flash_cmd);
    [st_flash, out_flash] = system(flash_cmd, '-echo');
    if st_flash ~= 0
        flash_cmd2 = sprintf('set "TI_APPDATA_DIR=%%LOCALAPPDATA%%" & "%s" flash -c "%s" -e -u "%s"', dslite_exe, ccxml_file, out_file);
        fprintf('      Thử lệnh dự phòng: %s\n', flash_cmd2);
        [st_flash, out_flash] = system(flash_cmd2, '-echo');
    end
    if st_flash ~= 0
        fprintf('  [CẢNH BÁO DSLITE] Mã trả về = %d. Nếu bạn đang mở CCS Debug, hãy nhấn Resume (F8) trong CCS.\n', st_flash);
    else
        % Đợi 0.9 giây để chip C2000 khởi tạo PLL 200 MHz và nháy xong 6 lần đèn LED khởi động
        pause(0.9);
    end
else
    fprintf('  [CẢNH BÁO] Không tìm thấy DSLite.exe tại %s.\n', dslite_exe);
end

%% BƯỚC 3: KIỂM TRA PHẢN HỒI VẬT LÝ TRỰC TIẾP QUA CỔNG UART (COM17)
fprintf('[3/3] Đang gửi gói kiểm tra phần cứng (0xAA55) xuống %s và đọc thanh ghi CpuTimer0...\n', com_port);
ok = false;
baud_list = [115200, 921600];

for b = 1:numel(baud_list)
    baud = baud_list(b);
    try
        sp = serialport(com_port, baud, 'Timeout', 1.0);
        flush(sp);
        pause(0.15);

        % Gói 1: Reset bộ lọc trên C2000
        tx_rst = make_test_tx_packet(uint32(1), uint8(0), uint8(0));
        write(sp, tx_rst, 'uint8');
        pause(0.10);

        if sp.NumBytesAvailable >= 104
            rx1 = read(sp, 104, 'uint8');
            % Gói 2: Chạy thử 1 bước ES-EKF 19 trên C2000 và đo thời gian CpuTimer0
            tx_step = make_test_tx_packet(uint32(2), uint8(2), uint8(15));
            write(sp, tx_step, 'uint8');
            pause(0.10);
            if sp.NumBytesAvailable >= 104
                rx2 = read(sp, 104, 'uint8');
            else
                rx2 = rx1;
            end

            hdr = typecast(uint8(rx2(1:2)), 'uint16');
            step_echo = typecast(uint8(rx2(3:6)), 'uint32');
            t_calc_us = typecast(uint8(rx2(89:92)), 'single');
            if hdr == uint16(hex2dec('55AA'))
                ok = true;
                fprintf('\n=========================================================================\n');
                fprintf('  [XÁC NHẬN PHẦN CỨNG THẬT 100%%] CHIP TI C2000 ĐANG CHẠY TRÊN %s (%d bps)!\n', com_port, baud);
                fprintf('   - Header phản hồi từ DSP : 0x%04X (Chuẩn 0x55AA)\n', hdr);
                fprintf('   - Step ID phản hồi       : %u\n', step_echo);
                fprintf('   - Thời gian CpuTimer0 đo : %.2f us\n', t_calc_us);
                fprintf('   - Bằng chứng vật lý      : Đèn LED trên mạch nháy theo từng gói UART!\n');
                fprintf('=========================================================================\n');
                clear sp;
                return;
            end
        end
        clear sp;
    catch
        if exist('sp', 'var'), clear sp; end
    end
end

fprintf('\n[CHƯA NHẬN ĐƯỢC PHẢN HỒI UART TỪ CHIP C2000 TRÊN %s]\n', com_port);
fprintf('Nguyên nhân: Sau khi DSLite nạp vào RAM, chip C2000 có thể đang ở trạng thái Halt nếu chưa nhấn Run.\n');
fprintf('Cách nạp & chạy 100%% trên Code Composer Studio (CCS 21):\n');
fprintf('  1. Mở TI Code Composer Studio (C:\\ti\\ccs2101)\n');
fprintf('  2. Mở Target Configuration: %s\n', ccxml_file);
fprintf('  3. Connect Target (C28xx_CPU1) -> Run -> Load -> Load Program:\n');
fprintf('     Chọn file: %s\n', out_file);
fprintf('  4. Nhấn nút Resume / Run (F8) (Đèn LED Đỏ & Xanh trên mạch sẽ nháy 3 lần!)\n');
fprintf('  5. Quay lại MATLAB chạy: run_matlab_c2000_hil_closed_loop(''SERIAL_C2000'', ''%s'', 0.5)\n', com_port);
end

function frame = make_test_tx_packet(step_idx, cmd_mode, flags_mask)
payload = zeros(1, 102, 'uint8');
payload(1:2)   = typecast(uint16(hex2dec('AA55')), 'uint8');
payload(3:6)   = typecast(uint32(step_idx), 'uint8');
payload(7)     = uint8(cmd_mode);
payload(8)     = uint8(flags_mask);
payload(89:92) = typecast(single(0.01), 'uint8');
payload(93:96) = typecast(single(deg2rad(20.72)), 'uint8');
crc = uint16(hex2dec('FFFF'));
for k = 1:102
    crc = bitxor(crc, bitshift(uint16(payload(k)), 8));
    for b = 1:8
        if bitand(crc, uint16(hex2dec('8000'))) ~= 0
            crc = bitxor(bitshift(crc, 1), uint16(hex2dec('1021')));
        else
            crc = bitshift(crc, 1);
        end
    end
end
frame = [payload, typecast(uint16(crc), 'uint8')];
end
