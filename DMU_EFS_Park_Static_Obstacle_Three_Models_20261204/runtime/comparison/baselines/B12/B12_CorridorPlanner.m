function out=B12_CorridorPlanner(cfg,scenario,maxSeconds)
%B12_CORRIDORPLANNER Width-conditioned target-line parking candidates.
% The initial target line is inside the lane; a reverse slot line is fixed
% at the slot center. Kinematic connectors are checked against the entire
% car body and are only accepted when the continuous path is certified.
if nargin<3,maxSeconds=38;end
t0=tic;out=struct('path',zeros(0,4),'success',false, ...
    'checkedCandidates',0,'targetLinePose',nan(1,3), ...
    'entryPose',nan(1,3),'maneuverCount',NaN, ...
    'smoothingAccepted',false,'reason','No safe corridor candidate');
if exist('reedsSheppConnection','class')~=8
    out.reason='Robotics System Toolbox reedsSheppConnection unavailable';return;
end
if scenario.laneWidth>=5.6
    stageY=[scenario.qStart(2),scenario.qStart(2)-0.2];
    entryY=[0.40,0.55,0.70];
elseif scenario.laneWidth>=4.7
    stageY=[scenario.qStart(2),scenario.qStart(2)-0.2];
    entryY=[0.40,0.55];
else
    stageY=[scenario.qStart(2),scenario.qStart(2)-0.2];
    entryY=[0.40,0.55];
end
stageX=[6.4,6.8,6.0,7.2,5.6];
rs=reedsSheppConnection('MinTurningRadius',cfg.vehicle.Rmin);
best=inf;
for x=stageX
  for y=stageY
    if toc(t0)>maxSeconds,break;end
    stage=[x,y,0];
    approach=CM_HermiteParkingPath([scenario.qStart;stage], ...
        max(80,ceil((x-scenario.qStart(1))/0.045)),1);
    if any(CM_ClearanceProfile(approach,scenario,cfg)<cfg.safe.minClearance+0.02)
        continue;
    end
    for ey=entryY
      entry=[0,ey,pi/2];
      [segments,costs]=connect(rs,stage,entry,'PathSegments','all');
      tailN=max(2,ceil((ey-scenario.qGoal(2))/0.04)+1);
      slotTail=[zeros(tailN,1),linspace(ey,scenario.qGoal(2),tailN)', ...
          repmat(pi/2,tailN,1),-ones(tailN,1)];
      for j=1:numel(segments)
        if toc(t0)>maxSeconds,break;end
        if ~isfinite(costs(j))||~isfinite(segments{j}.Length),continue;end
        out.checkedCandidates=out.checkedCandidates+1;
        seg=segments{j};
        arclen=unique([linspace(0,seg.Length,ceil(seg.Length/0.04)+1), ...
            cumsum(abs(seg.MotionLengths))]);
        arclen=arclen(arclen>=0 & arclen<=seg.Length+1e-8);
        [mid,~]=interpolate(seg,arclen);
        if size(mid,1)<2,continue;end
        bridge=[mid,inferGear(mid)];
        path=[approach;bridge;slotTail];
        if ~B12_CertifyPath(path,scenario,cfg),continue;end
        switches=sum(diff(sign(path(:,4)))~=0);
        len=sum(hypot(diff(path(:,1)),diff(path(:,2))));
        score=len+0.4*switches;
        if score<best
            best=score;out.path=path;out.success=true;
            out.targetLinePose=stage;out.entryPose=entry;
            out.maneuverCount=switches+1;
            out.reason='Certified width-conditioned target-line path';
        end
      end
    end
  end
end
out.elapsedTime=toc(t0);

    function gear=inferGear(p)
        dp=diff(p(:,1:2));dth=atan2(sin(diff(p(:,3))),cos(diff(p(:,3))));
        th=p(1:end-1,3)+dth/2;
        gear=sign(dp(:,1).*cos(th)+dp(:,2).*sin(th));
        gear(gear==0)=1;gear=[gear;gear(end)];
    end
end
