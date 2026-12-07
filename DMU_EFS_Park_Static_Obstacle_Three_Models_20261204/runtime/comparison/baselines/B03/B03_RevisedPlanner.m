function result=B03_RevisedPlanner(cfg,sc)
% Anytime feasible-pool NLP, reference trust regions and fixed support signs.
clock=tic;budget=120;if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
originalCandidate=B03_AnytimePSRO(cfg,sc);raw=originalCandidate.finalPath;seedSearch=originalCandidate.extra;
front=[];if isempty(raw),front=RP_Reference(sc,cfg,min(90,.75*budget));raw=front.path;end
frontendTime=toc(clock);pool={};logs={};costs=[];best=raw;reference=raw;
for iteration=1:4
    if isempty(reference)||budget-toc(clock)<2,break;end
    policy=struct('mode','psro','radius',.25*iteration,'angle',deg2rad(5+5*iteration));
    [candidate,log]=B04_NonlinearTrajectoryOCP(reference,sc,cfg,min(30,budget-toc(clock)),policy);
    logs{end+1}=log; %#ok<AGROW>
    if ~isempty(candidate)
        pool{end+1}=candidate;costs(end+1)=log.finalObjective;reference=candidate; %#ok<AGROW>
        [~,index]=min(costs);best=pool{index};
        if abs(log.initialObjective-log.finalObjective)<1e-4,break;end
    end
end
optimized=[];if ~isempty(pool),optimized=best;end
extra=struct('nativeRawPath',raw,'nativeOptimizedPath',optimized,'feasibleNLPPool',{pool}, ...
    'frontendTime',frontendTime,'backendTime',toc(clock)-frontendTime, ...
    'originalCandidate',originalCandidate, ...
    'poolCosts',costs,'solverLogs',{logs},'front',front,'seedSearch',seedSearch,'runtimeBudgetSeconds',budget, ...
    'optimizationAccepted',~isempty(pool),'reproductionStatus', ...
    'PSRO mechanism adaptation: growing trust regions and smooth fixed support planes; not exact triangle-area signs or IPOPT discretization');
result=CM_FinalizeResult('B03-Anytime trust-region NLP (adapted)',best,sc,cfg,extra,toc(clock));
end
