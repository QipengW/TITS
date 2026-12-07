function result=B07_RevisedPlanner(cfg,sc)
clock=tic;budget=120;if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
rng(CM_Seed(cfg,13));originalCandidate=B07_ImprovedRRT(cfg,sc);raw=originalCandidate.finalPath;
if isempty(raw)
    search=RP_RRT(sc,cfg,max(.1,(budget-toc(clock))*.65));raw=search.path;
else
    search=struct('path',raw,'success',true,'elapsedTime',toc(clock),'originalMechanism',originalCandidate.extra);
end
frontendTime=toc(clock);optimized=[];graph=struct();
if ~isempty(raw)&&toc(clock)<budget,[optimized,graph]=B07_GraphOptimize(raw,sc,cfg,max(.1,budget-toc(clock)));end
selected=raw;if ~isempty(optimized),selected=optimized;end
extra=struct('nativeRawPath',raw,'nativeOptimizedPath',optimized,'search',search,'graph',graph, ...
    'originalCandidate',originalCandidate, ...
    'frontendTime',frontendTime,'backendTime',toc(clock)-frontendTime, ...
    'runtimeBudgetSeconds',budget,'reproductionStatus','Entry-biased RRT/graph mechanism adaptation; not exact authors graph/out-of-slot implementation');
result=CM_FinalizeResult('B07-kinematic RRT + directed graph (adapted)',selected,sc,cfg,extra,toc(clock));
end
