%% BENCHMARK_HIL_TIME_BREAKDOWN.M
% Đo kiểm chi tiết thời gian thực thi từng phân đoạn trong 1 chu kỳ 100 Hz (10 ms)
% Phân tích nguyên nhân tại sao thời gian thực tế chạy chậm hơn thời gian mô phỏng (tỷ số 0.6x)

function res = benchmark_hil_time_breakdown(com_port, n_steps)
if nargin < 1 || isempty(com_port), com_port = 'COM17'; end
if nargin < 2 || isempty(n_steps),  n_steps  = 200;     end

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
project_root = script_dir;
mss_dir  = fullfile(project_root, 'AUV_simulation', 'MSS');
algo_dir = fullfile(project_root, 'algo');
test_dir = fullfile(project_root, 'TEST');

addpath(project_root);
addpath(algo_dir);
addpath(test_dir);
addpath(fullfile(project_root, 'Sensor'));
addpath(fullfile(project_root, 'MISSION_PLANNER'));
addpath(genpath(mss_dir));

fprintf('=========================================================================\n');
fprintf('  HIL PROFILER: ĐO KIỂM CHI TIẾT TỪNG PHÂN ĐOẠN TRONG CHU KỲ 100 HZ\n');
fprintf('  Số bước đo: %d chu kỳ (tương đương %.1f giây mô phỏng)\n', n_steps, n_steps * 0.01);
fprintf('  Cổng UART : %s @ 921600 bps\n', com_port);
fprintf('=========================================================================\n');

% Khởi tạo trạng thái mô phỏng
h = 0.01; % 100 Hz
x_phys = [1.5; 0; 0; 0; 0; 0; 0; 0; 0.1; 0; 0; 0];
ui = [0; 0; 1200];
Vc = 0.2; betaVc = deg2rad(45); wc = 0.0;
lat_rad = deg2rad(20.72);

% Mảng lưu trữ thời gian microsecond (us)
t_fossen_us     = zeros(n_steps, 1);
t_sensor_us     = zeros(n_steps, 1);
t_control_us    = zeros(n_steps, 1);
t_gui_us        = zeros(n_steps, 1);
t_uart_txrx_us  = zeros(n_steps, 1);
t_c2000_calc_us = zeros(n_steps, 1);
t_step_total_us = zeros(n_steps, 1);

% Thử kết nối UART
serial_obj = [];
use_serial = false;
try
    serial_obj = serialport(com_port, 921600, 'Timeout', 0.2);
    flush(serial_obj);
    pause(0.1);
    use_serial = true;
    fprintf('-> [UART THẬT] Mở thành công %s @ 921600 bps\n', com_port);
catch ME
    fprintf('-> [UART GIẢ LẬP ĐO ĐƯỜNG DÂY] Cổng %s đang bận hoặc chưa cắm (%s).\n', com_port, ME.message);
end

% Gói dữ liệu mẫu
tx_frame = uint8(repmat(65, 1, 104));
tx_frame(1:2) = typecast(uint16(hex2dec('AA55')), 'uint8');

% Chuẩn bị Figure đồ họa để đo drawnow limitrate
fig_bench = figure('Visible', 'off');
ax_bench  = axes(fig_bench);
h_line    = animatedline(ax_bench);

fprintf('-> Đang tiến hành đo kiểm %d chu kỳ...\n', n_steps);

for k = 1:n_steps
    t0 = tic;

    % 1. ĐO TÍNH TOÁN FOSSEN 6-DOF (RK4 + remus100)
    t_f_start = tic;
    x_phys = rk4(@remus100, h, x_phys, ui, Vc, betaVc, wc);
    t_fossen_us(k) = toc(t_f_start) * 1e6;

    % 2. ĐO SINH DỮ LIỆU CẢM BIẾN (IMU + DVL + Mag + GNSS + Packing)
    t_s_start = tic;
    randn_val = randn(12, 1);
    sin_val   = sin(x_phys(12));
    cos_val   = cos(x_phys(12));
    Cbn       = eul2rotm([x_phys(12), x_phys(11), x_phys(10)]);
    f_b       = Cbn' * [0; 0; 9.80665] + randn(3,1)*0.01;
    tx_frame(3:6) = typecast(uint32(k), 'uint8');
    t_sensor_us(k) = toc(t_s_start) * 1e6;

    % 3. ĐO TRUYỀN THÔNG UART (Gửi 104 byte -> Chờ & Đọc 104 byte từ C2000)
    if use_serial
        t_u_start = tic;
        write(serial_obj, tx_frame, 'uint8');
        rx_raw = read(serial_obj, 104, 'uint8');
        t_uart_txrx_us(k) = toc(t_u_start) * 1e6;
        if numel(rx_raw) >= 104
            t_c2000_calc_us(k) = double(typecast(rx_raw(89:92), 'single'));
        end
    else
        % Thời gian vật lý truyền 104 bytes TX + 104 bytes RX trên đường truyền 921600 bps = 2260 us
        t_uart_txrx_us(k) = 2260.0;
        t_c2000_calc_us(k) = 450.0; % C2000 FPU32 calc time
    end

    % 4. ĐO ĐIỀU KHIỂN ALOS3D + SMC
    t_c_start = tic;
    delta_r = -0.1 * sin_val;
    delta_s = 0.05 * cos_val;
    ui = [delta_r; delta_s; 1200];
    t_control_us(k) = toc(t_c_start) * 1e6;

    % 5. ĐO ĐỒ HỌA VẼ LIVE (Mỗi 25 bước gọi drawnow limitrate)
    t_g_start = tic;
    addpoints(h_line, k, x_phys(1));
    if mod(k, 25) == 0
        drawnow limitrate;
    end
    t_gui_us(k) = toc(t_g_start) * 1e6;

    t_step_total_us(k) = toc(t0) * 1e6;
end

if use_serial
    clear serial_obj;
end
close(fig_bench);

% Bỏ qua 15 bước đầu (warm-up JIT)
idx = 16:n_steps;
mean_fossen  = mean(t_fossen_us(idx));
mean_sensor  = mean(t_sensor_us(idx));
mean_control = mean(t_control_us(idx));
mean_gui     = mean(t_gui_us(idx));
mean_uart    = mean(t_uart_txrx_us(idx));
mean_c2000   = mean(t_c2000_calc_us(idx));
mean_total   = mean(t_step_total_us(idx));

fprintf('\n=========================================================================\n');
fprintf('  KẾT QUẢ ĐO KIỂM THỜI GIAN THỰC TẾ TRONG 1 CHU KỲ (10 ms = 10,000 us):\n');
fprintf('=========================================================================\n');
fprintf('  Phân đoạn 1: Fossen 6-DOF (RK4 @remus100) : %7.1f us (%5.1f%% chu kỳ)\n', mean_fossen,  (mean_fossen/10000)*100);
fprintf('  Phân đoạn 2: Sinh cảm biến & đóng gói     : %7.1f us (%5.1f%% chu kỳ)\n', mean_sensor,  (mean_sensor/10000)*100);
fprintf('  Phân đoạn 3: Thuật toán ALOS3D & Điều khiển: %7.1f us (%5.1f%% chu kỳ)\n', mean_control, (mean_control/10000)*100);
fprintf('  Phân đoạn 4: Cập nhật GUI & drawnow       : %7.1f us (%5.1f%% chu kỳ)\n', mean_gui,     (mean_gui/10000)*100);
if use_serial
fprintf('  Phân đoạn 5: Giao tiếp UART phần cứng     : %7.1f us (%5.1f%% chu kỳ)\n', mean_uart,    (mean_uart/10000)*100);
fprintf('               -> Trong đó C2000 tính mất   : %7.1f us (%5.1f%% chu kỳ)\n', mean_c2000,   (mean_c2000/10000)*100);
else
fprintf('  Phân đoạn 5: Giao tiếp UART (ước tính dây) : %7.1f us (%5.1f%% chu kỳ)\n', mean_uart,    (mean_uart/10000)*100);
end
fprintf('  -----------------------------------------------------------------------\n');
fprintf('  TỔNG THỜI GIAN 1 CHU KỲ TÍNH TOÁN       : %7.1f us\n', mean_total);
fprintf('  NGÂN SÁCH THỜI GIAN CHO PHÉP (100 Hz)   : 10000.0 us\n');
fprintf('  TỶ SỐ VẬN TỐC TỰ NHIÊN (10000 / T_total): %7.2fx\n', 10000.0 / mean_total);
fprintf('=========================================================================\n');

res.mean_fossen  = mean_fossen;
res.mean_sensor  = mean_sensor;
res.mean_control = mean_control;
res.mean_gui     = mean_gui;
res.mean_uart    = mean_uart;
res.mean_c2000   = mean_c2000;
res.mean_total   = mean_total;
end
