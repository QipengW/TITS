function [path,h]=B03_CreateReference(R,cfg,scenario)
%B03_CREATEREFERENCE Feasible Hybrid A* initialization for PSRO.
path=zeros(0,4);h=struct('success',false,'expandedNodes',0,'path',path);
terminal=B03_GoalOutArc(R,cfg,scenario);
if isempty(terminal)||any(CM_ClearanceProfile(terminal,scenario,cfg)<cfg.safe.minClearance+0.002),return;end
bridge=terminal(1,1:3);
c=cfg;c.hybrid.step=(bridge(1)-scenario.qStart(1))/round((bridge(1)-scenario.qStart(1))/0.25);
c.hybrid.goalTol=0.11;c.hybrid.headingTol=0.08;
c.hybrid.xyResolution=0.20;c.hybrid.thetaResolution=0.10;
c.hybrid.wRisk=0.65;c.hybrid.wHeur=1.08;c.hybrid.maxIter=5000;
h=RiskAwareHybridAStar(c,scenario,scenario.qStart,bridge);
if ~h.success||isempty(h.path)||...
        norm(h.path(end,1:2)-bridge(1:2))>0.12||...
        abs(WrapToPiLocal(h.path(end,3)-bridge(3)))>0.08
    return;
end
candidate=[h.path;terminal];
if B03_CertifyCandidate(candidate,scenario,cfg),path=candidate;end
end
