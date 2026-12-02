function y = calibration_replay_step(packet,cfg,noise)
%#codegen
% Packet columns: acceleration, gyro, magnetometer (three each), GNSS
% position/velocity/heading (seven), depth, DVL (three), update flags
% [GNSS, depth, DVL, mag] and reset. All filter inputs are in SI units.
% Output columns: rotation vector (degrees), scale (percent), four
% acceptance flags, alignment complete, calibration locked on this step.
persistent x P Q a
if isempty(x) || packet(25) ~= 0
    x = zeros(20,1);
    P = zeros(19);
    Q = zeros(19);
    a = [1; zeros(10,1)];
end
imu = packet(1:6);
mag = packet(7:9);
gnss = packet(10:16);
depth = packet(17);
dvl = packet(18:20);
flags = packet(21:24);
accepted = zeros(4,1);
locked = 0;
if a(1) < 3
    [a,~,x,P,Q] = esekf19_align(a,imu,mag,gnss,depth,flags,cfg,noise);
else
    [x,P,accepted,~,diagnostic] = esekf19_step(x,P,Q,imu(4:6),imu(1:3), ...
        gnss,depth,dvl,flags,cfg,mag);
    if isfield(diagnostic,'lock_calib')
        locked = double(diagnostic.lock_calib);
    else
        locked = NaN; % A reference kernel can predate this diagnostic.
    end
end
y = [x(18:20)*180/pi; x(17)*100; accepted; double(a(1)==3); locked];
end
