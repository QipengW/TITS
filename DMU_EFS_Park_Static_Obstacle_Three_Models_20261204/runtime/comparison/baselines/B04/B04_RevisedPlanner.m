function result=B04_RevisedPlanner(cfg,scenario)
% Mechanism adaptation: independent Hybrid A* + genuine hybrid rolling NMPC.
% fmincon and reference objective differ from the paper's IPOPT formulation.
clock=tic;budget=120;
if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
raw=[];fallback=[];front=[];
for radius=cfg.vehicle.Rmin+[.005,.08,.16,.26]
    [candidate,initialization]=B03_CreateReference(radius,cfg,scenario);
    if ~isempty(candidate),raw=candidate;fallback=initialization;break;end
end
if isempty(raw),front=RP_Reference(scenario,cfg,min(90,.75*budget));raw=front.path;end
frontendTime=toc(clock);optimized=[];ocp=struct();fullOCP=struct();executed=false;ocpPath=[];rollingPath=[];
if ~isempty(raw)&&toc(clock)<budget
    executed=true;
    % Source paper Eq.(6)-(10): cubic initialization + full-time nonlinear
    % state/control optimization. Native rolling execution is a separate log.
    [ocpPath,fullOCP]=B04_NonlinearTrajectoryOCP(raw,scenario,cfg,max(.1,budget-toc(clock)),struct('mode','b04'));
    trackingReference=raw;if ~isempty(ocpPath),trackingReference=ocpPath;optimized=ocpPath;end
    if budget-toc(clock)>1
        [rollingPath,ocp]=B04_RecedingNMPC(trackingReference,scenario,cfg,max(.1,budget-toc(clock)));
    end
end
selected=raw;if ~isempty(optimized),selected=optimized;end
nativeTrackingTime=0;if isfield(ocp,'elapsedTime'),nativeTrackingTime=ocp.elapsedTime;end
nativeTimingGenerated=isfield(fullOCP,'nativeRollout');nativeTimingPassed=false;
if nativeTimingGenerated
    own=fullOCP.nativeRollout;spacing=diff(own(:,1));
    nativeTimingPassed=fullOCP.candidateAccepted&&max(abs(own(:,5)))<=1+1e-8&&max(abs(own(:,7)))<=.6+1e-8 ...
        &&max(abs(own(:,6)))<=cfg.vehicle.deltaMax+1e-8&&max(abs(diff(own(:,7))./spacing))<=1+1e-8 ...
        &&max(abs(diff(own(:,6))./spacing))<=.6+1e-8;
end
extra=struct('nativeRawPath',raw,'nativeOptimizedPath',optimized,'front',front, ...
    'frontendTime',frontendTime,'backendTime',max(0,toc(clock)-frontendTime-nativeTrackingTime), ...
    'nativeTrackingTime',nativeTrackingTime,'nativeTrackingAttempted',isfield(ocp,'completed'),'nativeTrackingPassed',isfield(ocp,'completed')&&ocp.completed, ...
    'nativeTimingGenerated',nativeTimingGenerated,'nativeTimingPassed',nativeTimingPassed, ...
    'analyticFallback',fallback,'ocp',ocp,'fullHorizonOCP',fullOCP,'nativeOCPPath',ocpPath,'nativeRollingPath',rollingPath,'nonlinearSolverExecuted',executed, ...
    'runtimeBudgetSeconds',budget,'stageDefinition','Hybrid A* + paper cubic/full-time OCP; rolling NMPC execution separately reported', ...
    'reproductionStatus','Paper full-time state/control objective and cubic initialization adapted to fmincon, exact circular dynamics and dense collision; additional rolling NMPC is not an equivalent IPOPT reproduction');
result=CM_FinalizeResult('B04-Hybrid A* + nonlinear MPC (adapted)',selected,scenario,cfg,extra,toc(clock));
end
