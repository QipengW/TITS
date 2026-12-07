function traj = JerkLimitedVelocityProfile(path, params, cfg)
%JERKLIMITEDVELOCITYPROFILE  Minimum-jerk arc-length timing profile.
x = path(:,1); y = path(:,2); theta = path(:,3);
s = [0; cumsum(hypot(diff(x),diff(y)))];
Sf = s(end);
if Sf < 1e-6
    traj = zeros(1,7);
    return;
end
Tf = max(cfg.traj.totalTime, Sf/max(params(8),0.1));
t = (0:cfg.traj.dt:Tf)';
tau = min(max(t/Tf,0),1);
sRef = Sf*(10*tau.^3 - 15*tau.^4 + 6*tau.^5);
v = Sf/Tf*(30*tau.^2 - 60*tau.^3 + 30*tau.^4);
a = Sf/Tf^2*(60*tau - 180*tau.^2 + 120*tau.^3);
v = min(v, params(8));
xRef = interp1(s,x,sRef,'pchip');
yRef = interp1(s,y,sRef,'pchip');
thRef = interp1(s,unwrap(theta),sRef,'pchip');
% Curvature along path.
metricsPath = [x,y,theta,path(:,4)]; %#ok<NASGU>
dx = gradient(x,s); dy = gradient(y,s);
ddx = gradient(dx,s); ddy = gradient(dy,s);
kappa = (dx.*ddy - dy.*ddx)./max((dx.^2+dy.^2).^(3/2),1e-6);
kRef = interp1(s,kappa,sRef,'pchip');
traj = [t, xRef, yRef, WrapToPiLocal(thRef), v, kRef, a];
end
