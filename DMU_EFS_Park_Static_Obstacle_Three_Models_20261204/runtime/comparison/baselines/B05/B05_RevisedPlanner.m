function result=B05_RevisedPlanner(cfg,sc)
% Paper mCMA operations; whole-path shooting is a disclosed task adaptation.
clock=tic;budget=120;
if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
rng(CM_Seed(cfg,11));raw=B05_GoalOutManeuver(zeros(10,1),sc,cfg,.04);front=[];fallback=[];
if abs(WrapToPiLocal(sc.qStart(3)))>1e-8||isempty(raw)||any(CM_ClearanceProfile(raw,sc,cfg)<cfg.safe.minClearance)
    front=RP_Reference(sc,cfg,min(90,.75*budget));raw=front.path;
end
frontendTime=toc(clock);optimized=[];evolution=struct();template=struct();
if ~isempty(raw)&&toc(clock)<budget
    template=RP_ControlTemplate(raw,cfg);n=template.dimension;
    fun=@(z)RP_ControlFitness(z,template,sc,cfg);
    [decision,evolution]=B05_mCMA_Core(fun,zeros(n,1),-ones(n,1),ones(n,1), ...
        struct('seconds',max(.1,budget-toc(clock)),'generations',2000,'lambda',16));
    candidate=RP_ControlDecode(decision,template,.04);
    [~,violation]=RP_ControlFitness(decision,template,sc,cfg);
    if violation<=1e-8 && min(CM_ClearanceProfile(candidate,sc,cfg))>=cfg.safe.minClearance,optimized=candidate;end
end
selected=raw;if ~isempty(optimized),selected=optimized;end
extra=struct('nativeRawPath',raw,'nativeOptimizedPath',optimized,'front',front,'fallback',fallback, ...
    'frontendTime',frontendTime,'backendTime',toc(clock)-frontendTime, ...
    'evolution',evolution,'template',template,'runtimeBudgetSeconds',budget, ...
    'reproductionStatus','CMA mechanism adaptation; whole-path controls instead of original local waypoint problem; positive covariance weights');
result=CM_FinalizeResult('B05-mCMA-SF (revised adapted)',selected,sc,cfg,extra,toc(clock));
end
