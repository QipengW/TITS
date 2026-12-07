function branch=B13_GoalOutBranch(R,scenario,cfg,ds)
%B13_GOALOUTBRANCH One target-tree branch with straight + quarter-circle.
if nargin<4,ds=0.04;end
branch=zeros(0,4);
if R<cfg.vehicle.Rmin,return;end
q=[0 0 pi/2];arc=q;
arcLength=R*pi/2;nArc=max(2,ceil(arcLength/ds));step=arcLength/nArc;
steer=-atan(cfg.vehicle.L/R);
for i=1:nArc
    q=VehicleKinematicStep(q,step,steer,cfg.vehicle.L);
    arc(end+1,:)=q; %#ok<AGROW>
end
straight=scenario.qStart(2)-scenario.qGoal(2)-arc(end,2);
if straight<=0,return;end
q=scenario.qGoal;nStraight=max(2,ceil(straight/ds));exit=zeros(nStraight+size(arc,1),3);exit(1,:)=q;
for i=1:nStraight
    q=VehicleKinematicStep(q,straight/nStraight,0,cfg.vehicle.L);
    exit(i+1,:)=q;
end
for i=2:size(arc,1)
    idx=nStraight+i;
    exit(idx,1:2)=q(1:2)+arc(i,1:2)-arc(1,1:2);
    exit(idx,3)=arc(i,3);
end
exit(end,3)=0;
branch=[flipud(exit),-ones(size(exit,1),1)];
branch(end,1:3)=scenario.qGoal;
end
