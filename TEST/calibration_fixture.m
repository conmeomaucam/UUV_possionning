function f = calibration_fixture(scenario)
% Surface kinematics and independent body-to-DVL rotation for replay.
ins = VN_210_S('spec');
dvl = DVL_A125('spec');
bar = Bar_10XT('spec');
dt = 0.01;
lat = deg2rad(20.72);
g = gravity_fossen(lat,0,false);
r = [0.5;-0.1;0.2]; % IMU to acoustic origin, expressed in body FRD
ie = 7.292115e-5*[cos(lat);0;-sin(lat)];
f.cfg = [dt;g;ie;6378137;6356752.3;tan(lat);0;r;dvl.noise_floor; ...
    dvl.noise_slope;ins.gnss.pos_v;ins.gnss.vel;ins.gnss.heading; ...
    bar.sigma_depth_nominal;ins.acc.bias_tau;ins.gyro.arw; ...
    double(scenario=="locked");ins.mag.declination;deg2rad(ins.heading_accuracy_mag_deg)];
f.noise = [ins.acc.vrw;ins.gyro.arw;ins.acc.bias_instab;ins.acc.bias_tau; ...
    ins.gyro.bias_rw;1e-5;1e-5;dt];
f.ins = ins; f.dvl = dvl; f.bar = bar; f.lat = lat;
f.truth = [1.5;-2;3;1.5]; % rotation vector in degrees and scale in percent
if scenario=="reversed", f.truth = -f.truth; end
if scenario=="zero", f.truth(:) = 0; end
b = deg2rad(f.truth(1:3));
f.mount = expm(-[0,-b(3),b(2);b(3),0,-b(1);-b(2),b(1),0]);
f.t = (0:3500)'*dt;
s = max(0,f.t-5);
ramp = (1-cos(pi*min(s/3,1)))/2;
maneuver = double(scenario~="straight");
roll = maneuver*ramp.*deg2rad(8*sin(2*pi*s/7));
pitch = maneuver*ramp.*deg2rad(5*sin(2*pi*s/11));
yaw = deg2rad(30) + maneuver*ramp.*deg2rad(30*sin(2*pi*s/16));
course = yaw + maneuver*ramp.*deg2rad(6*sin(2*pi*s/8));
speed = ramp.*(2 + maneuver*0.5*sin(2*pi*s/13));
depth = 0.15 + maneuver*ramp.*0.06.*sin(2*pi*s/9);
if scenario=="depth"
    depth = 0.15 + 0.75*(1-cos(pi*min(s/15,1)))/2;
end
f.v = [speed.*cos(course),speed.*sin(course),gradient(depth,dt)];
f.p = [cumtrapz(f.t,f.v(:,1:2)),depth];
acc = [gradient(f.v(:,1),dt),gradient(f.v(:,2),dt),gradient(f.v(:,3),dt)];
rd = gradient(roll,dt); pd = gradient(pitch,dt); yd = gradient(yaw,dt);
f.omega = [rd-yd.*sin(pitch),pd.*cos(roll)+yd.*sin(roll).*cos(pitch), ...
    -pd.*sin(roll)+yd.*cos(roll).*cos(pitch)];
n = numel(s);
f.C = zeros(3,3,n); f.force = zeros(n,3); f.gyro = zeros(n,3); f.vBody = zeros(n,3);
for k=1:n
    cr=cos(roll(k)); sr=sin(roll(k)); cp=cos(pitch(k)); sp=sin(pitch(k));
    cy=cos(yaw(k)); sy=sin(yaw(k));
    C=[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr; ...
       sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr;-sp,cp*sr,cp*cr];
    v = f.v(k,:)';
    en = [v(2)/f.cfg(6);-v(1)/f.cfg(7);-v(2)*tan(lat)/f.cfg(6)];
    f.C(:,:,k)=C;
    f.force(k,:) = (C'*(acc(k,:)'-[0;0;g]+cross(2*ie+en,v)))';
    f.gyro(k,:) = f.omega(k,:) + (C'*(ie+en))';
    f.vBody(k,:) = (C'*v)';
end
f.pointVelocity = f.vBody + cross(f.omega,repmat(r',n,1),2);
f.yaw = yaw;
end
