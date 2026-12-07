function result=B06_ATWS_BilevelCorridor(cfg,scenario)
%B06_ATWS_BILEVELCORRIDOR Adaptive motion primitives + bilevel corridor.
% Reproduces the two main mechanisms of TVT 2024: risk/deviation-dependent
% primitive time windows and low-/high-risk corridor smoothing.
t0=tic;s=CM_AdaptiveMotionPrimitiveSearch(scenario.qStart,scenario.qGoal,scenario,cfg,struct('stepMin',0.18,'stepMax',0.68,'riskScale',0.75));
if isempty(s.path),h=RiskAwareHybridAStar(cfg,scenario,scenario.qStart,scenario.qGoal);p=h.path;else,p=s.path;end
p=CM_ResamplePath(p,110);cl=CM_ClearanceProfile(p,scenario,cfg);low=max(0.03,min(0.40,0.55*cl-0.04));high=max(low+0.03,min(0.70,0.92*cl));ref=p;
for it=1:70
  for i=2:size(p,1)-1
    sm=0.34*(0.5*(p(i-1,1:2)+p(i+1,1:2))-p(i,1:2)); cand=p(i,1:2)+sm; d=cand-ref(i,1:2); nd=norm(d);
    % Low-risk corridor is preferred. High-risk corridor is allowed with penalty.
    lim=low(i); if mod(it,5)==0,lim=high(i);end; if nd>lim,d=d/max(nd,eps)*lim;end; cand=ref(i,1:2)+d;
    q=[cand p(i,3)];c=ComputeVehicleClearance(q,scenario.obstacles,cfg);if c>=0.02 && (c>=cfg.safe.minClearance || lim<=low(i)+1e-9),p(i,1:2)=cand;end
  end
  ph=CM_PathHeading(p(:,1:2),sign(p(:,4)));p(:,3)=ph(:,3);
end
p(1,1:3)=scenario.qStart;p(end,1:3)=scenario.qGoal;p=CM_EnsurePath4(p,1);
extra=struct('search',s,'lowRiskCorridor',low,'highRiskCorridor',high,'initialPath',ref);
result=CM_FinalizeResult('B06-ATWS + Bilevel Corridor',p,scenario,cfg,extra,toc(t0));
end
