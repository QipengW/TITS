function path=B04_AnalyticTerminal(R,scenario,cfg)
%B04_ANALYTICTERMINAL Analytic 90-degree parking expansion for Hybrid A*.
path=zeros(0,4);if R<cfg.vehicle.Rmin,return;end
step=0.05;arcLength=R*pi/2;nArc=ceil(arcLength/step);
q=[0 0 pi/2];arc=zeros(nArc+1,3);arc(1,:)=q;
for k=1:nArc
    q=VehicleKinematicStep(q,arcLength/nArc,-atan(cfg.vehicle.L/R),cfg.vehicle.L);
    arc(k+1,:)=q;
end
straight=scenario.qStart(2)-scenario.qGoal(2)-arc(end,2);
if straight<=0,return;end
nStraight=ceil(straight/step);q=scenario.qGoal;
exit=zeros(nStraight+nArc+1,3);exit(1,:)=q;
for k=1:nStraight
    q=VehicleKinematicStep(q,straight/nStraight,0,cfg.vehicle.L);
    exit(k+1,:)=q;
end
for k=2:nArc+1
    exit(nStraight+k,1:2)=q(1:2)+arc(k,1:2);
    exit(nStraight+k,3)=arc(k,3);
end
exit(end,3)=0;
path=[flipud(exit),-ones(size(exit,1),1)];
path(end,1:3)=scenario.qGoal;
end
