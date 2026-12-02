function report = check_calibration_logic(f,enforce)
if nargin<2, enforce=true; end
names=["YawRotation";"YawAndScale";"ScaleOnly";"LeverArm";"VelocityJacobian"; ...
    "ZeroMag";"NaNMag";"VerticalMag";"FallbackHeading";"SingleAntennaYaw"];
residual=zeros(numel(names),1);
limit=[repmat(1e-12,5,1);zeros(5,1)];
cfg=f.cfg; cfg(3:5)=0;
x=zeros(20,1); x(7)=1; x(4)=2;
cfg(10:12)=0;
x(20)=deg2rad(3);
yawReference = 2*[cosd(3);-sind(3);0];
residual(1)=norm(esekf19_dvl_model(x,zeros(3,1),cfg)-yawReference);
x(17)=0.015;
residual(2)=norm(esekf19_dvl_model(x,zeros(3,1),cfg)-1.015*yawReference);
x(20)=0;
residual(3)=norm(esekf19_dvl_model(x,zeros(3,1),cfg)-[2.03;0;0]);
x(4)=0; x(17)=0; cfg(10:12)=[0.5;0;0];
residual(4)=norm(esekf19_dvl_model(x,[0;0;1],cfg)-[0;0.5;0]);
% Central differences of velocity with the physical Earth radii. The
% measurement is affine in velocity, so a 1 m/s step avoids roundoff.
x(4:6)=[2;1;0.1]; x(18:20)=deg2rad([2;-1;3]); cfg=f.cfg;
[~,H]=esekf19_dvl_model(x,zeros(3,1),cfg);
for j=4:6
    dx=zeros(20,1); dx(j)=1;
    a=esekf19_dvl_model(x+dx,zeros(3,1),cfg);
    b=esekf19_dvl_model(x-dx,zeros(3,1),cfg);
    residual(5)=max(residual(5),norm((a-b)/2-H(:,j)));
end
gnss=zeros(7,1); gnss(7)=NaN;
a=zeros(11,1); a(1)=2;
invalidMag=[0 0 0; NaN 0 0; 0 0 1]';
for j=1:3
    m=invalidMag(:,j);
    [next,done]=esekf19_align(a,zeros(6,1),m,gnss,0,[1;1;0;1],cfg,f.noise);
    residual(5+j)=double(done || next(3)~=0);
end
gnss(7)=0.3;
[next,~]=esekf19_align(a,zeros(6,1),zeros(3,1),gnss,0,[1;1;0;1],cfg,f.noise);
residual(9)=double(next(3)~=1 || abs(next(7)-sin(0.3))>=1e-12);
[z,valid]=VN_210_S('gnss',f.ins,zeros(3,1),[2;0;0],0.7,VN_210_S('init',f.ins,7));
residual(10)=double(valid || ~isnan(z(7)));
report=table(names,residual,limit,residual<=limit,'VariableNames',{'Test','Error','Limit','Passed'});
if enforce
    assert(all(report.Passed),'Failed calibration checks: %s',strjoin(names(~report.Passed),', '));
end
end
