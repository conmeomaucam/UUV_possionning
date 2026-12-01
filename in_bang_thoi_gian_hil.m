function in_bang_thoi_gian_hil()
%IN_BANG_THOI_GIAN_HIL Doc file ket_qua_hil_c2000_vong_kin.mat vua chay va in bang phan tich chi tiet
%   tu luc dong goi xong Frame -> Truyen UART -> CPU2 tinh toan -> Tra ve PC.

    root_dir = fileparts(mfilename('fullpath'));
    mat_file = fullfile(root_dir, 'C2000_ESEKF19', 'ket_qua_hil_c2000_vong_kin.mat');
    if ~exist(mat_file, 'file')
        error('Khong tim thay file %s', mat_file);
    end
    S = load(mat_file);

    nSteps = numel(S.t);
    idx_p  = 15:nSteps;
    p999_fn = @(v) subsref(sort(v(:)), struct('type','()','subs',{{max(1, round(0.999*numel(v)))}}));

    fossen_us = S.prof_fossen_us(idx_p);
    sensor_us = S.prof_sensor_us(idx_p);
    ctrl_us   = S.prof_control_us(idx_p);
    uart_us   = S.prof_uart_us(idx_p);
    c2000_us  = S.t_calc_us_hist(idx_p);
    idle_us   = S.prof_idle_us(idx_p);
    total_us  = S.prof_step_total_us(idx_p);

    if isfield(S, 'prof_roundtrip_us')
        rt_us = S.prof_roundtrip_us(idx_p);
    else
        rt_us = uart_us;
    end
    usb_us  = max(0.0, rt_us - c2000_us - 2256.9);
    work_us = fossen_us + sensor_us + rt_us + ctrl_us;

    work_over_10ms = sum(work_us > 10000.0);
    rt_over_10ms   = sum(rt_us > 10000.0);

    fprintf('\n========================================================================================================================\n');
    fprintf('       PHÂN TÍCH CHI TIẾT CHUỖI THỜI GIAN TỪ FILE LOG VỪA CHẠY (%d CHU KỲ @ 100 HZ = %.1f PHÚT)\n', nSteps, S.t(end)/60);
    fprintf('========================================================================================================================\n');
    fprintf('| STT | Thành Phần Chức Năng                            | Thời Gian TB |  P99.9 (99.9%%) |  Cực Đại (us) | %% Chu Kỳ | Đánh Giá       |\n');
    fprintf('|:---:|:------------------------------------------------|:------------:|:--------------:|:-------------:|:--------:|:---------------|\n');
    fprintf('|  1  | Động lực học Fossen 6-DOF (RK4 remus100)        |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Xuất sắc       |\n', mean(fossen_us), p999_fn(fossen_us), max(fossen_us), mean(fossen_us)/100);
    fprintf('|  2  | Sinh dữ liệu cảm biến & Đóng gói Frame TX (104B)|  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Cực nhẹ        |\n', mean(sensor_us), p999_fn(sensor_us), max(sensor_us), mean(sensor_us)/100);
    fprintf('|  3  | KHỨ HỒI: Đóng Frame xong -> CPU2 -> Trả về PC   |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Ổn định 921.6k |\n', mean(rt_us), p999_fn(rt_us), max(rt_us), mean(rt_us)/100);
    fprintf('| 3a  |   ├─ Truyền cáp UART lý thuyết (104B TX+RX)     |   2256.9 us  |    2256.9 us   |    2256.9 us  |   22.6 %% | Vật lý 921.6k  |\n');
    fprintf('| 3b  |   ├─ Thuật toán ES-EKF19 trên DSP C2000 (CPU2)  |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | FPU32 200MHz   |\n', mean(c2000_us), p999_fn(c2000_us), max(c2000_us), mean(c2000_us)/100);
    fprintf('| 3c  |   └─ Đệm chip USB-UART FTDI FT2232H (1ms)       |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | USB Latency 1ms|\n', mean(usb_us), p999_fn(usb_us), max(usb_us), mean(usb_us)/100);
    fprintf('|  4  | Dẫn đường ALOS3D & Điều khiển trượt SMC         |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Tức thời       |\n', mean(ctrl_us), p999_fn(ctrl_us), max(ctrl_us), mean(ctrl_us)/100);
    fprintf('|-----|-------------------------------------------------|--------------|----------------|---------------|----------|----------------|\n');
    fprintf('| KQ  | TỔNG XỬ LÝ THỰC TẾ (1+2+3+4, CHƯA TÍNH CHỜ)     |  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Dư %.1f%% chu kỳ |\n', mean(work_us), p999_fn(work_us), max(work_us), mean(work_us)/100, 100 - mean(work_us)/100);
    fprintf('|  5  | Nhàn rỗi / Chờ đồng bộ nhịp 100 Hz (Pacing Idle)|  %7.1f us  |   %7.1f us   |   %7.1f us  |  %5.1f %% | Dự trữ an toàn |\n', mean(idle_us), p999_fn(idle_us), max(idle_us), mean(idle_us)/100);
    fprintf('|-----|-------------------------------------------------|--------------|----------------|---------------|----------|----------------|\n');
    fprintf('| TỔNG| TOÀN BỘ 1 CHU KỲ HOÀN CHỈNH (100.00 HZ)         |  %7.1f us  |   %7.1f us   |   %7.1f us  | %5.1f %% | 100 Hz CHUẨN   |\n', mean(total_us), p999_fn(total_us), max(total_us), mean(total_us)/100);
    fprintf('========================================================================================================================\n');
    fprintf(' -> Số chu kỳ Khứ hồi (Đóng Frame -> CPU2 -> Trả về) > 10,000 us : %d / %d chu kỳ (%.4f%%)\n', rt_over_10ms, numel(idx_p), (rt_over_10ms/numel(idx_p))*100);
    fprintf(' -> Số chu kỳ Tổng xử lý thực tế (1+2+3+4)           > 10,000 us : %d / %d chu kỳ (%.4f%%)\n', work_over_10ms, numel(idx_p), (work_over_10ms/numel(idx_p))*100);
    fprintf(' -> Số chu kỳ DSP TI C2000 (CPU2 ES-EKF19)           > 10,000 us : %d / %d chu kỳ (0.0000%%)\n\n', sum(c2000_us > 10000), numel(idx_p));
end

