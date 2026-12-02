function [err,stable,pass]=calibration_score(f,y)
% Log of R_est' * R_true, using unit quaternions for stable small angles.
v=-deg2rad(y(:,1:3)); angle=vecnorm(v,2,2);
factor=0.5*ones(size(angle)); nz=angle>0;
factor(nz)=sin(angle(nz)/2)./angle(nz);
qe=v.*factor; we=cos(angle/2);
t=-deg2rad(f.truth(1:3))'; a=norm(t);
qt=t/2; if a>0, qt=t*(sin(a/2)/a); end
wt=cos(a/2); qt=repmat(qt,size(v,1),1);
w=we*wt+sum(qe.*qt,2);
xyz=we.*qt-wt*qe-cross(qe,qt,2);
xyz(w<0,:)=-xyz(w<0,:);
len=vecnorm(xyz,2,2); mult=2*ones(size(w)); nz=len>0;
mult(nz)=2*atan2(len(nz),abs(w(nz)))./len(nz);
err=[-rad2deg(xyz.*mult),y(:,4)-f.truth(4)];
idx=find(f.t>=5);
ok=abs(err(idx,:))<[0.6 0.6 0.6 1];
ok=[ok,all(ok,2)];
stable=inf(1,5);
if y(idx(1),9)==1
    for j=1:5
        lastBad=find(~ok(:,j),1,'last');
        start=1; if ~isempty(lastBad), start=lastBad+1; end
        if start<=numel(idx) && f.t(end)-f.t(idx(start))>=5-1e-10
            stable(j)=f.t(idx(start))-5;
        end
    end
end
pass=isfinite(stable(5));
end
