function [result,efs]=run(cfg,sc,efs,options)
%RUN Complete planning/adaptation/verification pipeline with explicit failures.
if nargin<1||isempty(cfg),cfg=dmu.config();end
if nargin<2||isempty(sc),sc=dmu.scenario('narrow_perpendicular',cfg);end
if nargin<3||isempty(efs),efs=dmu.efsInit(cfg);end
if nargin<4,options=struct();end
default=struct('method','full','efsMode','dmu','usePSO',true,'useRisk',true, ...
    'useTransport',true,'useSupervisor',true,'useQP',true,'useTiming',true, ...
    'runTracking',true,'useDynamicCorridor',true,'useCurvatureRate',true);
names=fieldnames(default);
for i=1:numel(names),if ~isfield(options,names{i}),options.(names{i})=default.(names{i});end;end
rng(cfg.seed,'twister');tStart=tic;
result=struct('scenario',sc.name,'options',options,'seed',cfg.seed,'success',false, ...
    'planningSuccess',false,'safetyAccepted',false,'failureReason','','elapsedTime',0,'planningTime',0,'trackingTime',0, ...
    'expandedNodes',0,'rawPath',[],'finalPath',[],'trajectory',struct(),'tracking',struct(), ...
    'qp',struct('feasible',false,'solverSuccess',false,'candidateAccepted',false,'trials',0), ...
    'efsInfo',struct(),'adaptationFallback',false,'trackingSuccess',false);
result.metrics=dmu.metrics([],sc,cfg);
result.frontendTime=0;result.backendTime=0;result.timingTime=0;
planningCfg=cfg;
result.planningClearanceReserve=0;
if isfield(cfg.safe,'planningReserve')
    result.planningClearanceReserve=max(0,cfg.safe.planningReserve);
    planningCfg.safe.clearance=cfg.safe.clearance+result.planningClearanceReserve;
end
base=dmu.efsParameterPolicy([],cfg,0);
if ~options.useRisk,base.wRisk=0;end
stageClock=tic;[pilot,pilotInfo]=dmu.plan(sc,planningCfg,base,options);result.frontendTime=toc(stageClock);
result.expandedNodes=pilotInfo.expandedNodes;result.pilot=pilotInfo;
if isempty(pilot)
    result.failureReason=pilotInfo.reason;result.elapsedTime=toc(tStart);result.planningTime=result.elapsedTime;return;
end
result.pilotPath=pilot; % Observational logging only
pilotMetrics=dmu.metrics(pilot,sc,cfg);
features=dmu.riskFeatures(pilot,sc,cfg,struct('expandedNodes',pilotInfo.expandedNodes,'bridgeError',0));
result.riskFeatureVector=features; % Observational logging only
[x,result.transport]=dmu.riskTransport(features,cfg,options.useTransport);
[params,predictInfo]=dmu.efsPredict(efs,x,cfg,options.efsMode);
[params,result.supervisor]=dmu.supervise(params,pilot,sc,cfg,options.useSupervisor);
if ~options.useRisk,params.wRisk=0;end
% Project proposed geometric bounds onto the already demonstrated feasible
% envelope. This does not relax any physical limit. Unreachable reductions
% are reported, while risk costs, corridor weights and timing still adapt.
result.boundProjection=struct('requestedCurvature',params.kappaMax,'requestedRate',params.etaMax);
params.kappaMax=min(cfg.limits.maxCurvature,max(params.kappaMax,pilotMetrics.maxCurvature));
params.etaMax=min(cfg.limits.maxCurvatureRate,max(params.etaMax,pilotMetrics.maxCurvatureRate));
result.params=params;
if strcmpi(options.efsMode,'fixed')&&~options.useSupervisor
    raw=pilot;replan=pilotInfo;
else
    stageClock=tic;[raw,replan]=dmu.plan(sc,planningCfg,params,options);result.frontendTime=result.frontendTime+toc(stageClock);
    result.expandedNodes=result.expandedNodes+replan.expandedNodes;
    if isempty(raw)||~replan.success
        raw=pilot;params.kappaMax=base.kappaMax;params.etaMax=base.etaMax;
        result.params=params;result.adaptationFallback=true;
    end
end
result.replan=replan;result.rawPath=raw;
if isfield(replan,'terminal'),result.terminal=replan.terminal;end
rawM=dmu.metrics(raw,sc,cfg);
result.planningSuccess=rawM.terminalPositionError<=cfg.validation.positionTol && ...
    rawM.terminalHeadingError<=cfg.validation.headingTol && rawM.maxKinematicResidual<=cfg.validation.kinematicTol;
cfgSmooth=planningCfg;cfgSmooth.qp.dynamicCorridor=options.useDynamicCorridor;
smoothParams=params;
if ~options.useCurvatureRate,smoothParams.etaMax=inf;end
if options.useQP
    stageClock=tic;[path,result.qp]=dmu.smooth(raw,sc,cfgSmooth,smoothParams);result.backendTime=toc(stageClock);
else
    path=raw;
end
[accepted,result.validation]=dmu.validate(path,sc,cfg,params);
result.finalPath=path;result.metrics=result.validation.metrics;
result.safetyAccepted=accepted;
timingOK=true;trackingOK=true;
if accepted&&options.useTiming
    stageClock=tic;result.trajectory=dmu.timeScale(path,cfg,params);result.timingTime=toc(stageClock);
    timingOK=result.trajectory.limitsOK&&result.trajectory.cuspStopOK&& ...
        result.trajectory.distanceIntegrationError/max(result.metrics.pathLength,eps)<.002;
    result.planningTime=toc(tStart);
    if options.runTracking
        trackingTimer=tic;
        if strcmpi(options.method,'reverse_ha_nmpc')
            result.tracking=dmu.nmpcTrack(result.trajectory,sc,cfg);
        else
            result.tracking=dmu.track(result.trajectory,sc,cfg);
        end
        trackingOK=result.tracking.metrics.success;
        result.trackingTime=toc(trackingTimer);
    end
end
if result.planningTime==0,result.planningTime=toc(tStart);end
result.success=result.planningSuccess&&accepted&&timingOK;
result.trackingSuccess=trackingOK;
if ~accepted,result.failureReason=strjoin(result.validation.reasons,', ');
elseif ~timingOK,result.failureReason='Trajectory timing failed physical checks';end
feedback=struct('planningSuccess',result.planningSuccess,'safetyAccepted',result.safetyAccepted, ...
    'minClearance',result.metrics.minClearance,'qpFeasible',result.qp.feasible, ...
    'maxCurvatureRate',result.metrics.maxCurvatureRate,'baseline',struct( ...
    'minClearance',pilotMetrics.minClearance,'qpFeasible',false,'maxCurvatureRate',pilotMetrics.maxCurvatureRate));
[efs,update]=dmu.efsUpdate(efs,x,params,feedback,cfg,options.efsMode);
result.efsInfo=update;result.efsInfo.prediction=predictInfo;
result.efsInfo.ruleCount=numel(efs.rules);
if isfield(update,'created'),result.efsInfo.newRules=update.created;end
if isfield(update,'pruned'),result.efsInfo.prunedRules=update.pruned;end
if isfield(update,'ruleUtilization'),result.efsInfo.utilization=update.ruleUtilization;end
result.elapsedTime=toc(tStart);
end
