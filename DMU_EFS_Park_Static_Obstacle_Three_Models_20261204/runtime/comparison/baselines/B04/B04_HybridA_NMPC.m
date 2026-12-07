function result=B04_HybridA_NMPC(cfg,scenario)
%B04_HYBRIDA_NMPC Hybrid A* with safe analytic terminal connection.
% The full path is validated after optional receding-horizon refinement.
% The NMPC module here is a toolbox-free steering-search approximation.
t0=tic; best=zeros(0,4);record=struct('radius',{},'hybridSuccess',{}, ...
    'coarseSafe',{},'nmpcAccepted',{},'expanded',{}, ...
    'coarseLength',{},'refinedLength',{},'coarseMinClearance',{}, ...
    'refinedMinClearance',{});
Rs=cfg.vehicle.Rmin+[0.005 0.08 0.16 0.26];
for j=1:numel(Rs)
    if toc(t0)>45,break;end
    terminal=B04_AnalyticTerminal(Rs(j),scenario,cfg);
    r=struct('radius',Rs(j),'hybridSuccess',false,'coarseSafe',false, ...
        'nmpcAccepted',false,'expanded',0,'coarseLength',NaN, ...
        'refinedLength',NaN,'coarseMinClearance',NaN, ...
        'refinedMinClearance',NaN);
    if isempty(terminal)||any(CM_ClearanceProfile(terminal,scenario,cfg)<cfg.safe.minClearance+0.002)
        record(end+1)=r;continue; %#ok<AGROW>
    end
    bridge=terminal(1,1:3);
    c=cfg;c.hybrid.step=(bridge(1)-scenario.qStart(1))/round((bridge(1)-scenario.qStart(1))/0.28);
    c.hybrid.goalTol=0.11;c.hybrid.headingTol=0.08;
    c.hybrid.xyResolution=0.20;c.hybrid.thetaResolution=0.10;
    c.hybrid.wHeur=1.05;c.hybrid.wRisk=0.8;c.hybrid.maxIter=5000;
    h=RiskAwareHybridAStar(c,scenario,scenario.qStart,bridge);
    r.hybridSuccess=h.success;r.expanded=h.expandedNodes;
    if ~h.success||isempty(h.path),record(end+1)=r;continue;end %#ok<AGROW>
    if norm(h.path(end,1:2)-bridge(1:2))>=0.12 || ...
            abs(WrapToPiLocal(h.path(end,3)-bridge(3)))>=0.08
        record(end+1)=r;continue; %#ok<AGROW>
    end
    coarse=[h.path;terminal];
    r.coarseSafe=B04_CertifyCandidate(coarse,scenario,cfg);
    if ~r.coarseSafe,record(end+1)=r;continue;end %#ok<AGROW>
    coarseMetrics=ComputePathMetrics(coarse,scenario,cfg);
    r.coarseLength=coarseMetrics.pathLength;
    r.coarseMinClearance=coarseMetrics.minClearance;
    selected=coarse;
    % Receding-horizon steering refinement is proposed on the approach.
    % It is adopted only if the exact-body validator also accepts it.
    if size(h.path,1)>6
        trialApproach=CM_NMPCRefine(h.path,scenario,cfg, ...
            struct('H',4,'dt',0.12,'speed',0.70,'steerGrid',7, ...
                   'controlWeight',0.12,'rateWeight',0.30));
        trial=[trialApproach;terminal];
        if B04_CertifyCandidate(trial,scenario,cfg)
            refinedMetrics=ComputePathMetrics(trial,scenario,cfg);
            selected=trial;r.nmpcAccepted=true;
            r.refinedLength=refinedMetrics.pathLength;
            r.refinedMinClearance=refinedMetrics.minClearance;
        end
    end
    best=selected;record(end+1)=r;break; %#ok<AGROW>
end
if isempty(best),trajectory=[];else
    params=cfg.param.default;params(8)=1.0;
    trajectory=JerkLimitedVelocityProfile(best,params,cfg);
end
extra=struct('candidates',record,'trajectory',trajectory, ...
    'searchMechanism','Hybrid A* + analytic connection + steering-search NMPC');
result=CM_FinalizeResult('B04-Hybrid A* + NMPC',best,scenario,cfg,extra,toc(t0));
result.success=result.success&&~isempty(best);
end
