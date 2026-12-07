function result=B03_AnytimePSRO(cfg,scenario)
%B03_ANYTIMEPSRO Anytime, feasible-pool trust-region trajectory optimizer.
% A Hybrid A* path plus independently generated analytic terminal expansion
% is the feasible initialization. PSRO then contracts the turn-radius
% parameter inside a safety-aware trust region, retaining only fully
% feasible improvements. This is a local parameter-space adaptation of PSRO.
t0=tic;R0=cfg.vehicle.Rmin+0.35;
[reference,initialSearch]=B03_CreateReference(R0,cfg,scenario);
if isempty(reference)
    % Tight lanes need a near-limit branch before trust-region refinement.
    R0=cfg.vehicle.Rmin+0.005;
    [reference,initialSearch]=B03_CreateReference(R0,cfg,scenario);
end
pool=cell(0,1);scores=[];radii=[];history=zeros(0,5);
best=reference;bestR=R0;accepted=0;
if ~isempty(reference)
    m=ComputePathMetrics(reference,scenario,cfg);
    bestJ=m.pathLength+0.5*m.gearSwitches;
    pool{end+1}=reference;scores(end+1)=bestJ;radii(end+1)=R0;
    trust=0.10;
    for outer=1:10
        if toc(t0)>35,break;end
        % The trust radius is reduced near the obstacle clearance margin.
        clearance=CM_ClearanceProfile(best,scenario,cfg);
        slack=max(0,min(clearance)-cfg.safe.minClearance);
        trialRadius=max(cfg.vehicle.Rmin+0.004,bestR-min(trust,max(0.035,1.6*slack)));
        [trial,h]=B03_CreateReference(trialRadius,cfg,scenario);
        feasible=~isempty(trial);
        trialJ=inf;
        if feasible
            mt=ComputePathMetrics(trial,scenario,cfg);
            trialJ=mt.pathLength+0.5*mt.gearSwitches;
            pool{end+1}=trial;scores(end+1)=trialJ;radii(end+1)=trialRadius;
            if trialJ<bestJ-1e-6
                best=trial;bestJ=trialJ;bestR=trialRadius;
                accepted=accepted+1;trust=min(0.14,1.15*trust);
            else
                trust=max(0.012,0.5*trust);
            end
        else
            trust=max(0.012,0.5*trust);
        end
        history(end+1,:)=[outer,trialRadius,trialJ,feasible,h.expandedNodes]; %#ok<AGROW>
        if bestR<=cfg.vehicle.Rmin+0.005,break;end
    end
else
    bestJ=inf;trust=NaN;
end
initialScore=inf;if ~isempty(scores),initialScore=scores(1);end
extra=struct('initial',reference,'initialSearch',initialSearch, ...
    'solutionPool',{pool},'poolScores',scores,'poolRadii',radii, ...
    'history',history,'acceptedImprovements',accepted, ...
    'initialScore',initialScore, ...
    'bestScore',bestJ,'finalTrustRadius',trust, ...
    'searchMechanism','Hybrid A* initial path + PSRO radius trust region');
result=CM_FinalizeResult('B03-Anytime PSRO',best,scenario,cfg,extra,toc(t0));
result.success=result.success&&~isempty(best);
end
