function test_esekf19_regression_sync()
% Regression checks for gating, calibration locking and DVL diagnostics.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'algo'));
noise = [0.000392266; deg2rad(5/3600); 9.80665e-5; 1800; 6.944e-8; 1e-5; 1e-5; 0.01];
cfg = zeros(23, 1);
cfg(1:2) = [0.01; 9.81];
cfg(6:7) = [6378137; 6356752.3];
cfg(10:12) = [0.5; -0.1; 0.2];
cfg(13:20) = [0.002; 0.0015; 0.015; 0.02; deg2rad(0.3); 0.08; 1800; noise(2)];
cfg(22:23) = deg2rad([-1; 2]);
[x, P, Q] = esekf19_init(zeros(3, 1), 9.81, noise);
gyro = zeros(3, 1);
accel = [0; 0; -9.81];
gnss = [zeros(6, 1); -999];
dvl = zeros(3, 1);
mag = zeros(3, 1);

[x, P, status] = esekf19_step(x, P, Q, gyro, accel, gnss, 0, dvl, [1; 0; 0; 0], cfg, mag);
assert(status(1) == 1);
gnss(1) = 100;
gnss(4) = 2;
[jump, ~, status, nis] = esekf19_step(x, P, Q, gyro, accel, gnss, 0, dvl, [1; 0; 0; 0], cfg, mag);
assert(status(1) == 0 && nis(1) > 16.81 && abs(jump(1) - x(1)) < 0.01);

cfg(21) = 1;
P = eye(19) * 0.01;
P(16, 3) = 0.005;
P(3, 16) = 0.005;
[locked, ~, status] = esekf19_step(x, P, Q, gyro, accel, gnss, 0.1, dvl, [0; 1; 0; 0], cfg, mag);
assert(status(2) == 1 && locked(17) == x(17));
[~, rejectedP, status] = esekf19_step(x, P, Q, gyro, accel, gnss, 0, [10; 0; 0], [0; 0; 1; 0], cfg, mag);
assert(status(3) == 0 && abs(rejectedP(16, 3) - P(16, 3)) < 1e-12);

[~, ~, status, nis, diagnostic] = esekf19_step(x, P, Q, gyro, accel, gnss, 0, [0.1; 0; 0], [0; 0; 1; 0], cfg, mag);
assert(status(3) == 1);
diagnostic_nis = diagnostic.residual_dvl' * (diagnostic.S_dvl \ diagnostic.residual_dvl);
assert(abs(diagnostic_nis - nis(3)) < 1e-9);
[~, ~, status] = esekf19_step(x, P, Q, gyro, accel, gnss, 0, dvl, [0; 0; 0; 1], cfg, mag);
assert(status(4) == 0);
check_pitch_alignment(cfg,noise);
fprintf('ES-EKF regression checks passed.\n');
end

function check_pitch_alignment(cfg,noise)
% Một ăng-ten, thay chuyển động hoặc độ phủ GNSS trong cửa sổ căn chỉnh.
for condition = ["stationary","steady","accelerating","returnToSpeed","noFix","lateFix","verticalAccel"]
    a = [1; zeros(10,1)];
    for k = 1:300
        t = (k-1)*cfg(1);
        fix = mod(k,20)==0;
        speed = 2;
        imu = [0;0;-cfg(2);0;0;0];
        switch condition
            case "stationary"
                speed = 0;
            case "accelerating"
                speed = speed + 0.6*t;
                imu(1) = 0.6;
            case "returnToSpeed"
                speed = speed + max(0,1-abs(t-1)*2);
            case "noFix"
                fix = false;
            case "lateFix"
                fix = fix && t>=1.5;
            case "verticalAccel"
                imu(3) = imu(3)+0.3;
        end
        flags = [double(fix);0;0;double(mod(k,20)==0)];
        [a,done,~,P] = esekf19_align(a,imu,[1;0;0],[0;0;0;speed;0;0;-999],0,flags,cfg,noise);
        if done, break; end
    end
    assert(done && k==300 && isequal(size(a),[11 1]));
    expected = 3;
    if condition=="stationary" || condition=="steady", expected=0.5; end
    assert(abs(rad2deg(sqrt(P(8,8)))-expected)<1e-10);
    assert(abs(rad2deg(sqrt(P(7,7)))-0.5)<1e-10);
end
end
