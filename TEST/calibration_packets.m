function packet = calibration_packets(f,scenario,seed)
% Independent noise streams keep paired comparisons reproducible.
previous = rng;
restore = onCleanup(@() rng(previous));
rng(seed+10000,'twister'); % DVL_A125 uses the MATLAB global stream
insState = VN_210_S('init',f.ins,seed);
barState = Bar_10XT('init',f.bar,seed+20000);
n = numel(f.t);
packet = zeros(n,25);
packet(1,25) = 1;
packet(:,16) = -999; % wire-compatible unavailable yaw
for k=1:n
    [gyro,acc,insState] = VN_210_S('imu',f.ins,insState,f.gyro(k,:)',f.force(k,:)',f.cfg(1));
    packet(k,1:6) = [acc;gyro]';
    if mod(k-1,20) ~= 0, continue; end
    mag = VN_210_S('mag',f.ins,f.C(:,:,k),0.2,insState);
    [gnss,hasYaw] = VN_210_S('gnss',f.ins,f.p(k,:)',f.v(k,:)',NaN,insState);
    assert(~hasYaw && isnan(gnss(7)));
    [depth,~,valid,barState] = Bar_10XT('step',f.p(k,3),0.2,barState,f.bar,1025,f.lat);
    dvl = DVL_A125('step',f.vBody(k,:)',f.omega(k,:)',f.cfg(10:12),f.truth(4)/100,f.mount,f.dvl);
    if scenario=="bias", dvl(1)=dvl(1)+0.02; end
    packet(k,7:15) = [mag;gnss(1:6)]';
    packet(k,17:20) = [depth;dvl]';
    packet(k,21:24) = [f.p(k,3)<=0.5, valid, 1, 1];
end
end
