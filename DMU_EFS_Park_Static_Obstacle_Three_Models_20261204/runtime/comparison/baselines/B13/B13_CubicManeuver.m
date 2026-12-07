function path=B13_CubicManeuver(start,gear,length,kappa,cfg)
% Native target-tree edge: cubic-parabola curvature entry/exit + circular part.
% y=x^3/(6c), dx/ds=1/sqrt(1+x^4/(4c^2)); numerical arc-length inversion.
transition=min(.55,length/2);count=max(2,ceil(length/.035));h=length/count;
peak=min(abs(kappa),tan(cfg.vehicle.deltaMax)/cfg.vehicle.L);signK=sign(kappa);
if peak<1e-12,path=[start,gear];pose=start;for j=1:count,pose=VehicleKinematicStep(pose,gear*h,0,cfg.vehicle.L);path(end+1,:)=[pose,gear];end;return;end
c=transition/peak;
for iteration=1:5
    x=0;sub=100;ds=transition/sub;
    for j=1:sub,x=x+ds/sqrt(1+x^4/(4*c^2));end
    endpoint=x/c/(1+x^4/(4*c^2))^(1.5);c=c*endpoint/peak;
end
arc=linspace(0,transition,101);x=zeros(size(arc));
for j=2:numel(arc),ds=arc(j)-arc(j-1);x(j)=x(j-1)+ds/sqrt(1+x(j-1)^4/(4*c^2));end
curvature=x/c./(1+x.^4/(4*c*c)).^1.5;curvature=curvature*peak/max(curvature);
pose=start;path=[pose,gear];
for j=1:count
    s=(j-.5)*h;
    if s<transition,k=interp1(arc,curvature,s);
    elseif s>length-transition,k=interp1(arc,curvature,length-s);
    else,k=peak;end
    pose=VehicleKinematicStep(pose,gear*h,atan(cfg.vehicle.L*signK*k),cfg.vehicle.L);
    path(end+1,:)=[pose,gear]; %#ok<AGROW>
end
end
