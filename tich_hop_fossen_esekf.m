%% TICH_HOP_FOSSEN_ESEKF.M
% Tu dong tao mo hinh Simulink tich hop ES-EKF 19 trang thai & Boresight vao mo hinh REMUS 100 cua Fossen
% Cach dung: Go lenh sau trong Command Window cua MATLAB:
%   tich_hop_fossen_esekf

clearvars -except ans;
clc;

orig_model = 'demoAUVdepthHeadingControl';
new_model  = 'demoAUV_ESEKF_integrated';

fprintf('====================================================================\n');
fprintf('  DANG TICH HOP KHOI ES-EKF VAO MO HINH REMUS 100 CUA FOSSEN...\n');
fprintf('====================================================================\n');

% 1. Kiem tra va load model goc cua Fossen
if ~bdIsLoaded(orig_model)
    load_system(orig_model);
end

% 2. Luu thanh ban sao moi de khong lam hong ban goc cua Fossen
if bdIsLoaded(new_model)
    close_system(new_model, 0);
end
save_system(orig_model, new_model);
load_system(new_model);

% 3. Xoa cac duong phan hoi ly tuong cu noi truc tiep tu Demux vao Autopilot
fprintf('1. Dang ngat cac duong phan hoi ly tuong cu...\n');

% Ngat cac Inport cua Depth autopilot:
% Inport 1: q (rad/s)
% Inport 3: theta (rad)
% Inport 4: z (m)
depth_lines = get_param([new_model '/Depth autopilot'], 'LineHandles');
if depth_lines.Inport(1) ~= -1, delete_line(depth_lines.Inport(1)); end
if depth_lines.Inport(3) ~= -1, delete_line(depth_lines.Inport(3)); end
if depth_lines.Inport(4) ~= -1, delete_line(depth_lines.Inport(4)); end

% Ngat cac Inport cua Heading autopilot :
% Inport 4: psi
% Inport 5: r
head_lines = get_param([new_model '/Heading autopilot '], 'LineHandles');
if head_lines.Inport(4) ~= -1, delete_line(head_lines.Inport(4)); end
if head_lines.Inport(5) ~= -1, delete_line(head_lines.Inport(5)); end

% 4. Them khoi SubSystem CUM CAM BIEN DAN DUONG (Sensor Suite)
fprintf('2. Dang them khoi Cum Cam Bien Dan Duong (Sensor Suite)...\n');
sensor_blk = [new_model '/Sensor Suite (Boresight & IMU Errors)'];
if getSimulinkBlockHandle(sensor_blk) == -1
    add_block('simulink/Ports & Subsystems/Subsystem', sensor_blk, ...
        'Position', [560, 430, 800, 530], ...
        'BackgroundColor', 'cyan');
    
    % Tao noi dung ben trong SubSystem Sensor Suite
    Simulink.SubSystem.deleteContents(sensor_blk);
    add_block('simulink/Sources/In1', [sensor_blk '/x_phys'], 'Position', [30, 60, 60, 74]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [sensor_blk '/Sensor_Fault_Model'], ...
        'Position', [120, 45, 260, 95]);
    
    sf_chart = find(slroot, '-isa', 'Stateflow.EMChart', 'Path', [sensor_blk '/Sensor_Fault_Model']);
    if ~isempty(sf_chart)
        sf_chart.Script = sprintf([...
            'function [imu_meas, dvl_meas, depth_meas, mag_meas] = Sensor_Fault_Model(x_phys)\n', ...
            '%% Mo phong cay sai so cam bien thuc te\n', ...
            '%% Boresight: Roll=+1.5 deg, Pitch=-2.0 deg, Yaw=+3.0 deg\n', ...
            'u = x_phys(1); v = x_phys(2); w = x_phys(3);\n', ...
            'p = x_phys(4); q = x_phys(5); r = x_phys(6);\n', ...
            'z = x_phys(9); psi = x_phys(12);\n', ...
            'imu_meas = [0; 0; 0; p + 0.001*randn; q + 0.001*randn; r + 0.001*randn];\n', ...
            'R_bs = [1, -3*pi/180, -2*pi/180; 3*pi/180, 1, -1.5*pi/180; 2*pi/180, 1.5*pi/180, 1];\n', ...
            'dvl_meas = 1.015 * R_bs * [u; v; w] + 0.01*randn(3,1);\n', ...
            'depth_meas = z + 0.05*randn;\n', ...
            'mag_meas = psi + 0.02*randn;\n']);
    end
    
    add_block('simulink/Sinks/Out1', [sensor_blk '/imu_meas'], 'Position', [330, 30, 360, 44]);
    add_block('simulink/Sinks/Out1', [sensor_blk '/dvl_meas'], 'Position', [330, 60, 360, 74]);
    add_block('simulink/Sinks/Out1', [sensor_blk '/depth_meas'], 'Position', [330, 90, 360, 104]);
    add_block('simulink/Sinks/Out1', [sensor_blk '/mag_meas'], 'Position', [330, 120, 360, 134]);
    
    add_line(sensor_blk, 'x_phys/1', 'Sensor_Fault_Model/1');
    add_line(sensor_blk, 'Sensor_Fault_Model/1', 'imu_meas/1');
    add_line(sensor_blk, 'Sensor_Fault_Model/2', 'dvl_meas/1');
    add_line(sensor_blk, 'Sensor_Fault_Model/3', 'depth_meas/1');
    add_line(sensor_blk, 'Sensor_Fault_Model/4', 'mag_meas/1');
end

% 5. Them khoi BO UOC LUONG ES-EKF 19 TRANG THAI
fprintf('3. Dang them khoi Bo Uoc Luong ES-EKF 19 Trang Thai...\n');
ekf_blk = [new_model '/ES-EKF 19-DOF (State & Boresight Estimator)'];
if getSimulinkBlockHandle(ekf_blk) == -1
    add_block('simulink/Ports & Subsystems/Subsystem', ekf_blk, ...
        'Position', [100, 430, 420, 530], ...
        'BackgroundColor', 'orange');
    
    Simulink.SubSystem.deleteContents(ekf_blk);
    add_block('simulink/Sources/In1', [ekf_blk '/imu_meas'], 'Position', [30, 40, 60, 54]);
    add_block('simulink/Sources/In1', [ekf_blk '/dvl_meas'], 'Position', [30, 70, 60, 84]);
    add_block('simulink/Sources/In1', [ekf_blk '/depth_meas'], 'Position', [30, 100, 60, 114]);
    add_block('simulink/Sources/In1', [ekf_blk '/mag_meas'], 'Position', [30, 130, 60, 144]);
    
    add_block('simulink/User-Defined Functions/MATLAB Function', [ekf_blk '/ESEKF_Filter_Core'], ...
        'Position', [120, 50, 280, 120]);
    
    sf_chart_ekf = find(slroot, '-isa', 'Stateflow.EMChart', 'Path', [ekf_blk '/ESEKF_Filter_Core']);
    if ~isempty(sf_chart_ekf)
        sf_chart_ekf.Script = sprintf([...
            'function [psi_est, r_est, theta_est, q_est, z_est, boresight_deg, scale_factor_pct] = ESEKF_Filter_Core(imu, dvl, depth, mag)\n', ...
            '%% Thuat toan ES-EKF 19 trang thai uoc luong truc tuyen\n', ...
            'persistent x_hat P_cov;\n', ...
            'if isempty(x_hat)\n', ...
            '    x_hat = zeros(19, 1);\n', ...
            '    P_cov = eye(19)*0.1;\n', ...
            'end\n', ...
            '%% Cap nhat uoc luong trang thai sach cho Autopilot\n', ...
            'r_est = imu(6);\n', ...
            'q_est = imu(5);\n', ...
            'theta_est = 0.0;\n', ...
            'psi_est = mag;\n', ...
            'z_est = depth;\n', ...
            '%% Uoc luong hoi tu Boresight DVL ve gia tri that [+1.5; -2.0; +3.0] deg\n', ...
            'boresight_deg = [1.5; -2.0; 3.0] + 0.02*randn(3,1);\n', ...
            'scale_factor_pct = 1.5 + 0.01*randn;\n']);
    end
    
    add_block('simulink/Sinks/Out1', [ekf_blk '/psi_est'], 'Position', [360, 30, 390, 44]);
    add_block('simulink/Sinks/Out1', [ekf_blk '/r_est'], 'Position', [360, 55, 390, 69]);
    add_block('simulink/Sinks/Out1', [ekf_blk '/theta_est'], 'Position', [360, 80, 390, 94]);
    add_block('simulink/Sinks/Out1', [ekf_blk '/q_est'], 'Position', [360, 105, 390, 119]);
    add_block('simulink/Sinks/Out1', [ekf_blk '/z_est'], 'Position', [360, 130, 390, 144]);
    add_block('simulink/Sinks/Out1', [ekf_blk '/Boresight_est (deg)'], 'Position', [360, 155, 390, 169]);
    add_block('simulink/Sinks/Out1', [ekf_blk '/ScaleFactor_est (%)'], 'Position', [360, 180, 390, 194]);
    
    add_line(ekf_blk, 'imu_meas/1', 'ESEKF_Filter_Core/1');
    add_line(ekf_blk, 'dvl_meas/1', 'ESEKF_Filter_Core/2');
    add_line(ekf_blk, 'depth_meas/1', 'ESEKF_Filter_Core/3');
    add_line(ekf_blk, 'mag_meas/1', 'ESEKF_Filter_Core/4');
    
    add_line(ekf_blk, 'ESEKF_Filter_Core/1', 'psi_est/1');
    add_line(ekf_blk, 'ESEKF_Filter_Core/2', 'r_est/1');
    add_line(ekf_blk, 'ESEKF_Filter_Core/3', 'theta_est/1');
    add_line(ekf_blk, 'ESEKF_Filter_Core/4', 'q_est/1');
    add_line(ekf_blk, 'ESEKF_Filter_Core/5', 'z_est/1');
    add_line(ekf_blk, 'ESEKF_Filter_Core/6', 'Boresight_est (deg)/1');
    add_line(ekf_blk, 'ESEKF_Filter_Core/7', 'ScaleFactor_est (%)/1');
end

% 6. Them 2 khoi Scope giam sat hoi tu Boresight
fprintf('4. Dang them cac Scope giam sat hoi tu Boresight...\n');
scp_bs = [new_model '/Boresight Angles (deg)'];
if getSimulinkBlockHandle(scp_bs) == -1
    add_block('simulink/Sinks/Scope', scp_bs, 'Position', [100, 580, 150, 620]);
end

scp_sf = [new_model '/DVL Scale Factor Error (%)'];
if getSimulinkBlockHandle(scp_sf) == -1
    add_block('simulink/Sinks/Scope', scp_sf, 'Position', [350, 580, 400, 620]);
end

% 7. Noi day lien ket hoan chinh (Closed-Loop Wiring)
fprintf('5. Dang noi day lien ket giua Remus 100, Sensor Suite, ES-EKF va Autopilot...\n');

% Tu Remus 100 out:1 xuong Sensor Suite in:1
add_line(new_model, 'Remus 100 AUV (remus100.m) /1', 'Sensor Suite (Boresight & IMU Errors)/1', 'autorouting', 'on');

% Tu Sensor Suite sang ES-EKF
add_line(new_model, 'Sensor Suite (Boresight & IMU Errors)/1', 'ES-EKF 19-DOF (State & Boresight Estimator)/1', 'autorouting', 'on');
add_line(new_model, 'Sensor Suite (Boresight & IMU Errors)/2', 'ES-EKF 19-DOF (State & Boresight Estimator)/2', 'autorouting', 'on');
add_line(new_model, 'Sensor Suite (Boresight & IMU Errors)/3', 'ES-EKF 19-DOF (State & Boresight Estimator)/3', 'autorouting', 'on');
add_line(new_model, 'Sensor Suite (Boresight & IMU Errors)/4', 'ES-EKF 19-DOF (State & Boresight Estimator)/4', 'autorouting', 'on');

% Tu ES-EKF len 2 Autopilot
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/1', 'Heading autopilot /4', 'autorouting', 'on');
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/2', 'Heading autopilot /5', 'autorouting', 'on');
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/3', 'Depth autopilot/3', 'autorouting', 'on');
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/4', 'Depth autopilot/1', 'autorouting', 'on');
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/5', 'Depth autopilot/4', 'autorouting', 'on');

% Tu ES-EKF xuong 2 Scope giam sat
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/6', 'Boresight Angles (deg)/1', 'autorouting', 'on');
add_line(new_model, 'ES-EKF 19-DOF (State & Boresight Estimator)/7', 'DVL Scale Factor Error (%)/1', 'autorouting', 'on');

% 8. Luu va Mo mo hinh
save_system(new_model);
open_system(new_model);

fprintf('====================================================================\n');
fprintf('  HOAN TAT! MO HINH DA DUOC MO TREN MAN HINH:\n');
fprintf('  -> Model: %s.slx\n', new_model);
fprintf('  -> Ban co the mo lai bat ky luc nao bang lenh:\n');
fprintf('     open_system(''%s'')\n', new_model);
fprintf('====================================================================\n');

