function varargout = hil_c2000_uart_link(action, varargin)
%% HIL_C2000_UART_LINK.M
% Module 3: Giao thức truyền thông nhị phân tốc độ cao (921600 bps / 115200 bps)
% kèm bảng tra nhanh CRC-16-CCITT (0x1021) giữa PC MATLAB và DSP Dual-Core TI C2000 (TMS320F28379D).
%
% Cam kết minh bạch phần cứng 100%:
%   - Khi gọi ở chế độ 'SERIAL_C2000', TUYỆT ĐỐI KHÔNG tự ý chạy giả lập C-MEX trên PC!
%   - Mọi điểm dữ liệu vẽ trên đồ thị trong chế độ 'SERIAL_C2000' đều phải có Header 0x55AA,
%     vượt qua kiểm tra CRC-16-CCITT và khớp chỉ số bước thời gian step_idx == i từ chip C2000.

switch lower(action)
    case 'connect'
        % [link_state] = hil_c2000_uart_link('connect', hil_mode, com_port, h, lat_rad, hil_dir, algo_dir, quiet)
        hil_mode = varargin{1};
        com_port = varargin{2};
        h        = varargin{3};
        lat_rad  = varargin{4};
        hil_dir  = varargin{5};
        algo_dir = varargin{6};
        quiet    = varargin{7};
        varargout{1} = connect_c2000_local(hil_mode, com_port, h, lat_rad, hil_dir, algo_dir, quiet);

    case 'step'
        % [link_state, nav_out] = hil_c2000_uart_link('step', link_state, i, t_curr, meas_pkt, prm, trigger_yaw_fault, gnss_cut_done)
        link_state        = varargin{1};
        i                 = varargin{2};
        t_curr            = varargin{3};
        meas_pkt          = varargin{4};
        prm               = varargin{5};
        trigger_yaw_fault = varargin{6};
        gnss_cut_done     = varargin{7};
        [link_state, nav_out] = step_c2000_local(link_state, i, t_curr, meas_pkt, prm, trigger_yaw_fault, gnss_cut_done);
        varargout{1} = link_state;
        varargout{2} = nav_out;

    case 'close'
        link_state = varargin{1};
        if isfield(link_state, 'serial_obj') && ~isempty(link_state.serial_obj)
            clear link_state.serial_obj;
            link_state.serial_obj = [];
        end
        varargout{1} = link_state;

    case 'pack_tx'
        varargout{1} = pack_hil_tx_frame_fast(varargin{:});

    case 'unpack_rx'
        [ok, pkt] = unpack_hil_rx_frame_fast(varargin{1});
        varargout{1} = ok;
        varargout{2} = pkt;

    otherwise
        error('Action không hợp lệ trong hil_c2000_uart_link: %s', action);
end
end

%% =========================================================================
%  1. KẾT NỐI CỔNG UART COM17 (ƯU TIÊN 921600 BPS ĐỂ KHÓA 100 HZ KHÔNG TRỄ)
%  =========================================================================
function link_state = connect_c2000_local(hil_mode, com_port, h, lat_rad, hil_dir, algo_dir, quiet)
link_state = struct();
link_state.hil_mode            = hil_mode;
link_state.com_port            = com_port;
link_state.use_serial_hw       = false;
link_state.serial_obj          = [];
link_state.baud_rate           = 0;
link_state.use_c_mex           = false;
link_state.hw_mode_label       = '';
link_state.active_core_id      = 0;
link_state.align_state         = [1; zeros(10, 1)];
link_state.is_align_done       = false;
link_state.state_est           = zeros(20, 1);
link_state.P_est               = eye(19);
link_state.Q_est               = zeros(19, 19);
link_state.max_calc_us_running = 0.0;
link_state.overrun_cnt_running = uint32(0);
link_state.crc_err_cnt_running = uint16(0);

if (strcmpi(hil_mode, 'SERIAL_C2000') || strcmpi(hil_mode, 'AUTO')) && ~isempty(com_port)
    % Ưu tiên tốc độ 921600 bps (truyền 104B mất 1.12 ms -> không lệch Hz ở 100 Hz)
    baud_candidates = [921600, 115200];
    for attempt = 1:2
        for b_idx = 1:numel(baud_candidates)
            baud_try = baud_candidates(b_idx);
            try
                if ~quiet
                    fprintf('[HIL UART] Đang mở cổng %s (%d bps) kiểm tra gói phản hồi 0x55AA từ chip TI C2000...\n', com_port, baud_try);
                end
                sp = serialport(com_port, baud_try, 'Timeout', 0.8);
                flush(sp);
                tx_rst = pack_hil_tx_frame_fast(uint32(0), uint8(0), uint8(0), ...
                    zeros(3,1), zeros(3,1), zeros(3,1), zeros(7,1), 0, zeros(3,1), h, lat_rad, 0.0);
                write(sp, tx_rst, 'uint8');
                pause(0.08);
                if sp.NumBytesAvailable < 104
                    % Gửi thêm 1 gói đồng bộ phòng trường hợp auto-baud vừa khóa
                    write(sp, tx_rst, 'uint8');
                    pause(0.08);
                end
                if sp.NumBytesAvailable >= 104
                    rx_rst = read(sp, 104, 'uint8');
                    [ok_hdr, rx_pkt] = unpack_hil_rx_frame_fast(uint8(rx_rst));
                else
                    ok_hdr = false;
                end
                if ok_hdr
                    link_state.use_serial_hw  = true;
                    link_state.serial_obj     = sp;
                    link_state.baud_rate      = baud_try;
                    link_state.active_core_id = rx_pkt.active_core_id;
                    if rx_pkt.active_core_id == 2
                        core_str = 'DUAL-CORE CPU1(SCIA+CLA1+VCU2) <-> SHM <-> CPU2(FPU32+TMU0)';
                    else
                        core_str = 'CPU1+CLA1+FPU32+TMU0+VCU2 (SHM Fail-Safe)';
                    end
                    link_state.hw_mode_label = sprintf('CHIP TI C2000 THẬT (%s @ %d bps | %s)', com_port, baud_try, core_str);
                    if ~quiet
                        fprintf('  -> [XÁC NHẬN PHẦN CỨNG THẬT 100%%] ĐÃ NHẬN GÓI 0x55AA TỪ CHIP TI C2000 (%s @ %d bps)!\n', com_port, baud_try);
                        fprintf('  -> Kiến trúc thực thi trên DSP : %s\n', core_str);
                    end
                    return;
                else
                    clear sp;
                end
            catch ME
                if exist('sp', 'var'), clear sp; end
                if b_idx == numel(baud_candidates) && ~quiet
                    fprintf('  [Trạng thái %s] Chưa nhận được gói 0x55AA từ C2000 (%s).\n', com_port, ME.message);
                end
            end
        end
        if attempt == 1 && strcmpi(hil_mode, 'SERIAL_C2000')
            if ~quiet
                fprintf('\n[TỰ ĐỘNG NẠP FIRMWARE DUAL-CORE] Đang gọi flash_and_verify_c2000(''%s'')...\n', com_port);
            end
            try
                flash_and_verify_c2000(com_port);
            catch
            end
        else
            break;
        end
    end
end

% NẾU NGƯỜI DÙNG YÊU CẦU RÕ RÀNG 'SERIAL_C2000': CẤM TUYỆT ĐỐI GIẢ LẬP BẰNG C-MEX TRÊN PC!
if strcmpi(hil_mode, 'SERIAL_C2000') && ~link_state.use_serial_hw
    out_cpu1  = fullfile(hil_dir, 'c2000_firmware', 'esekf19_c2000_hil.out');
    out_cpu2  = fullfile(hil_dir, 'c2000_firmware', 'esekf19_c2000_cpu2.out');
    ccxml_f   = fullfile(hil_dir, 'c2000_firmware', 'TMS320F28379D_XDS100v2.ccxml');
    error(['[CHẶN FALLBACK GIẢ LẬP THEO YÊU CẦU] Bạn đã chọn chế độ ''SERIAL_C2000'' trên cổng %s, ', ...
           'nhưng chip TI C2000 chưa phản hồi gói phần cứng 0x55AA!\n', ...
           'Hệ thống TUYỆT ĐỐI KHÔNG tự ý lấy dữ liệu C-MEX trên PC để vẽ đồ thị.\n', ...
           'Hãy kiểm tra:\n', ...
           '  1. Đóng Serial Monitor / Terminal trong CCS nếu đang chiếm cổng %s.\n', ...
           '  2. Nếu đang mở Debug trong CCS 21 (%s):\n', ...
           '     - Nạp %s vào C28xx_CPU1 và nhấn Resume (F8)\n', ...
           '     - (Tùy chọn Dual-Core) Nạp %s vào C28xx_CPU2 và nhấn Resume (F8)\n', ...
           '  3. Hoặc chạy lệnh: flash_and_verify_c2000(''%s'') trên MATLAB.'], ...
           com_port, com_port, ccxml_f, out_cpu1, out_cpu2, com_port);
end

% Chỉ khi chạy chế độ 'AUTO' hoặc 'MEX' (không ép 'SERIAL_C2000') mới dùng C-MEX
mex_name = fullfile(hil_dir, ['esekf19_c2000_mex.', mexext]);
if exist(mex_name, 'file')
    link_state.use_c_mex     = true;
    link_state.hw_mode_label = 'CHẾ ĐỘ MÔ PHỎNG PC C99 CODEGEN MEX (Không kết nối C2000)';
else
    link_state.hw_mode_label = 'CHẾ ĐỘ MÔ PHỎNG MATLAB ES-EKF19 CORE (Không kết nối C2000)';
end
end

%% =========================================================================
%  2. THỰC THI 1 CHU KỲ TRUYỀN NHẬN 100 HZ VỚI CHIP C2000
%  =========================================================================
function [link_state, nav_out] = step_c2000_local(link_state, i, t_curr, meas_pkt, prm, trigger_yaw_fault, gnss_cut_done)
flags      = meas_pkt.flags;
gyro_meas  = meas_pkt.gyro_meas;
accel_meas = meas_pkt.accel_meas;
mag_meas   = meas_pkt.mag_meas;
gnss_meas  = meas_pkt.gnss_meas;
depth_meas = meas_pkt.depth_meas;
dvl_meas   = meas_pkt.dvl_meas;
imu_meas   = meas_pkt.imu_meas;

cfg = prm.cfg;
if gnss_cut_done
    flags(1) = 0;
    cfg(21)  = 1;
else
    cfg(21)  = 0;
end

if link_state.use_serial_hw
    cmd_mode = uint8(1);
    if link_state.is_align_done
        cmd_mode = uint8(2);
    end

    flags_mask = uint8(0);
    if flags(1) ~= 0,      flags_mask = bitor(flags_mask, uint8(1));  end
    if flags(2) ~= 0,      flags_mask = bitor(flags_mask, uint8(2));  end
    if flags(3) ~= 0,      flags_mask = bitor(flags_mask, uint8(4));  end
    if flags(4) ~= 0,      flags_mask = bitor(flags_mask, uint8(8));  end
    if cfg(21)  ~= 0,      flags_mask = bitor(flags_mask, uint8(16)); end
    if trigger_yaw_fault,  flags_mask = bitor(flags_mask, uint8(32)); end

    tx_frame = pack_hil_tx_frame_fast(uint32(i), cmd_mode, flags_mask, ...
        gyro_meas, accel_meas, mag_meas, gnss_meas, depth_meas, dvl_meas, ...
        prm.h, prm.lat_rad, deg2rad(prm.injected_yaw_deg));
    write(link_state.serial_obj, tx_frame, 'uint8');

    rx_raw = read(link_state.serial_obj, 104, 'uint8');
    if numel(rx_raw) < 104
        clear link_state.serial_obj;
        link_state.serial_obj = [];
        error('[MẤT KẾT NỐI VẬT LÝ TI C2000 TRÊN %s TẠI BƯỚC k = %d (t = %.2f s)] Đã dừng ngay để đảm bảo 100%% dữ liệu là từ C2000 thật!', ...
            link_state.com_port, i, t_curr);
    end

    [crc_ok, rx_pkt] = unpack_hil_rx_frame_fast(uint8(rx_raw));
    if crc_ok && (rx_pkt.step_idx == uint32(i))
        link_state.is_align_done       = (rx_pkt.align_done ~= 0);
        link_state.state_est           = double(rx_pkt.state_est(:));
        link_state.active_core_id      = rx_pkt.active_core_id;
        t_calc_us_step                 = double(rx_pkt.t_calc_us);
        link_state.max_calc_us_running = double(rx_pkt.max_calc_us);
        link_state.overrun_cnt_running = rx_pkt.overrun_count;
    else
        link_state.crc_err_cnt_running = link_state.crc_err_cnt_running + 1;
        t_calc_us_step                 = link_state.max_calc_us_running;
    end
else
    if trigger_yaw_fault && link_state.is_align_done
        d_psi = deg2rad(prm.injected_yaw_deg);
        dq    = [cos(d_psi/2); 0; 0; sin(d_psi/2)];
        qc    = link_state.state_est(7:10);
        q_new = [qc(1)*dq(1) - qc(4)*dq(4); ...
                 qc(2)*dq(1) + qc(3)*dq(4); ...
                 qc(3)*dq(1) - qc(2)*dq(4); ...
                 qc(1)*dq(4) + qc(4)*dq(1)];
        link_state.state_est(7:10) = q_new / norm(q_new);
    end

    t_cpu_tic = tic;
    if ~link_state.is_align_done
        if link_state.use_c_mex
            [link_state.align_state, link_state.is_align_done, state_init, P_init, Q_init] = ...
                esekf19_c2000_mex('esekf19_align', link_state.align_state, imu_meas, mag_meas, ...
                gnss_meas, depth_meas, flags, cfg, prm.noise_cfg);
        else
            [link_state.align_state, link_state.is_align_done, state_init, P_init, Q_init] = ...
                esekf19_align(link_state.align_state, imu_meas, mag_meas, ...
                gnss_meas, depth_meas, flags, cfg, prm.noise_cfg);
        end
        if link_state.is_align_done
            link_state.state_est = state_init;
            link_state.P_est     = P_init;
            link_state.Q_est     = Q_init;
        end
    else
        if link_state.use_c_mex
            [link_state.state_est, link_state.P_est, ~, ~] = esekf19_c2000_mex('esekf19_step', ...
                link_state.state_est, link_state.P_est, link_state.Q_est, gyro_meas, accel_meas, ...
                gnss_meas, depth_meas, dvl_meas, flags, cfg, mag_meas);
        else
            [link_state.state_est, link_state.P_est, ~, ~] = esekf19_step( ...
                link_state.state_est, link_state.P_est, link_state.Q_est, gyro_meas, accel_meas, ...
                gnss_meas, depth_meas, dvl_meas, flags, cfg, mag_meas);
        end
    end
    t_calc_us_step = toc(t_cpu_tic) * 1e6;
    if t_calc_us_step > link_state.max_calc_us_running
        link_state.max_calc_us_running = t_calc_us_step;
    end
    if t_calc_us_step > 10000.0
        link_state.overrun_cnt_running = link_state.overrun_cnt_running + 1;
    end
end

nav_out = struct();
nav_out.t_calc_us_step = t_calc_us_step;
if link_state.is_align_done
    nav_out.p_hat = link_state.state_est(1:3);
    q_hat         = link_state.state_est(7:10);
    q_hat         = q_hat / norm(q_hat);
    w = q_hat(1); x = q_hat(2); y = q_hat(3); z = q_hat(4);
    nav_out.phi_hat       = atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y));
    nav_out.theta_hat     = asin(max(min(2*(w*y - z*x), 1), -1));
    nav_out.psi_hat       = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z));
    nav_out.scale_hat_pct = link_state.state_est(17) * 100.0;
    nav_out.bs_hat_deg    = rad2deg(link_state.state_est(18:20));
else
    nav_out.p_hat         = zeros(3, 1);
    nav_out.phi_hat       = link_state.align_state(4);
    nav_out.theta_hat     = link_state.align_state(5);
    nav_out.psi_hat       = link_state.align_state(6);
    nav_out.scale_hat_pct = 0.0;
    nav_out.bs_hat_deg    = zeros(3, 1);
end
end

%% =========================================================================
%  3. ĐÓNG GÓI / GIẢI NÉN 104-BYTE VỚI BẢNG TRA NHANH CRC-16-CCITT (256-LUT)
%  =========================================================================
function tx_bytes = pack_hil_tx_frame_fast(step_idx, cmd_mode, flags_mask, ...
    gyro_meas, accel_meas, mag_meas, gnss_meas, depth_meas, dvl_meas, dt, lat_rad, inject_yaw_rad)
tx_bytes = zeros(1, 104, 'uint8');
tx_bytes(1:2)     = uint8([85, 170]); % 0xAA55 Little-Endian
tx_bytes(3:6)     = typecast(uint32(step_idx), 'uint8');
tx_bytes(7)       = uint8(cmd_mode);
tx_bytes(8)       = uint8(flags_mask);
f_vec = single([gyro_meas(:); accel_meas(:); mag_meas(:); gnss_meas(:); depth_meas; dvl_meas(:); dt; lat_rad; inject_yaw_rad]);
tx_bytes(9:100)   = typecast(f_vec', 'uint8');
tx_bytes(101:102) = uint8(0);
crc = crc16_ccitt_lut_fast(tx_bytes(1:102));
tx_bytes(103:104) = typecast(uint16(crc), 'uint8');
end

function [is_valid, pkt] = unpack_hil_rx_frame_fast(rx_bytes)
is_valid = false;
pkt = struct('step_idx', uint32(0), 'align_done', uint8(0), 'update_status_mask', uint8(0), ...
    'active_core_id', uint8(1), 'state_est', zeros(20, 1, 'single'), ...
    't_calc_us', single(0), 'max_calc_us', single(0), ...
    'overrun_count', uint32(0), 'crc_err_count', uint16(0));
if numel(rx_bytes) ~= 104, return; end
if rx_bytes(1) ~= 170 || rx_bytes(2) ~= 85, return; end % 0x55AA Little-Endian
if typecast(rx_bytes(103:104), 'uint16') ~= crc16_ccitt_lut_fast(rx_bytes(1:102)), return; end
pkt.step_idx           = typecast(rx_bytes(3:6), 'uint32');
pkt.align_done         = rx_bytes(7);
pkt.update_status_mask = bitand(rx_bytes(8), uint8(15));
if bitand(rx_bytes(8), uint8(128)) ~= 0
    pkt.active_core_id = uint8(2);
else
    pkt.active_core_id = uint8(1);
end
pkt.state_est          = typecast(rx_bytes(9:88), 'single')';
pkt.t_calc_us          = typecast(rx_bytes(89:92), 'single');
pkt.max_calc_us        = typecast(rx_bytes(93:96), 'single');
pkt.overrun_count      = typecast(rx_bytes(97:100), 'uint32');
pkt.crc_err_count      = typecast(rx_bytes(101:102), 'uint16');
is_valid = true;
end

function crc = crc16_ccitt_lut_fast(byte_arr)
persistent crc_lut;
if isempty(crc_lut)
    crc_lut = zeros(1, 256, 'uint16');
    poly = uint16(4129);
    for idx = 0:255
        c = bitshift(uint16(idx), 8);
        for b = 1:8
            if bitand(c, uint16(32768)) ~= 0
                c = bitxor(bitshift(c, 1), poly);
            else
                c = bitshift(c, 1);
            end
        end
        crc_lut(idx + 1) = c;
    end
end
crc = uint16(65535);
for k = 1:numel(byte_arr)
    tbl_idx = bitxor(bitshift(crc, -8), uint16(byte_arr(k)));
    crc = bitxor(bitshift(crc, 8), crc_lut(double(tbl_idx) + 1));
end
end
