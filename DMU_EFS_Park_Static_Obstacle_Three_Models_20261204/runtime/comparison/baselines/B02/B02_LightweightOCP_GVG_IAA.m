function result=B02_LightweightOCP_GVG_IAA(cfg,scenario)
%B02 Lightweight optimal trajectory planning (TITS 2024) reproduction.
% GVG is represented by a clearance-ridge weighted grid roadmap; IAA* uses
% adaptive heuristic weighting; a collision-free tunnel is then built and a
% lightweight iterative OCP surrogate smooths the route inside the tunnel.
t0=tic; opt=struct('res',0.22,'clearanceWeight',0.75,'margin',0.05,'adaptive',true);
coarse=CM_GridAStar(scenario.qStart,scenario.qGoal,scenario,cfg,opt);
if isempty(coarse)
 h=RiskAwareHybridAStar(cfg,scenario,scenario.qStart,scenario.qGoal);coarse=h.path;
else,h=struct('success',true,'expandedNodes',NaN);end
coarse=CM_ResamplePath(coarse,120); clr=CM_ClearanceProfile(coarse,scenario,cfg);
% Discrete-circle tunnel radius: vehicle-center free radius, capped for conditioning.
tunnel=max(0.04,min(0.65,clr-0.03)); p=coarse;
for it=1:65
    old=p;
    for i=2:size(p,1)-1
        cand=p(i,1:2)+0.32*(0.5*(p(i-1,1:2)+p(i+1,1:2))-p(i,1:2));
        delta=cand-coarse(i,1:2);nd=norm(delta);if nd>tunnel(i),delta=delta/max(nd,eps)*tunnel(i);end;cand=coarse(i,1:2)+delta;
        q=[cand p(i,3)];if ComputeVehicleClearance(q,scenario.obstacles,cfg)>0.02,p(i,1:2)=cand;end
    end
    hh=CM_PathHeading(p(:,1:2),1);p(:,3)=hh(:,3);if max(vecnorm(p(:,1:2)-old(:,1:2),2,2))<1e-4,break;end
end
p=CM_EnsurePath4(p,1);p(1,1:3)=scenario.qStart;p(end,1:3)=scenario.qGoal;
extra=struct('coarseTrajectory',coarse,'tunnelRadius',tunnel,'search',h,'note','GVG medial-axis is approximated by a clearance-weighted roadmap.');
result=CM_FinalizeResult('B02-Lightweight GVG-IAA*-Tunnel-OCP',p,scenario,cfg,extra,toc(t0));
end
