function result = CM_FinalizeResult(method,path,scenario,cfg,extra,elapsed)
%CM_FINALIZERESULT Standard result interface for all baselines.
if nargin<5 || isempty(extra), extra=struct(); end
if nargin<6, elapsed=NaN; end
nativeControls=[];if isnumeric(path)&&size(path,2)>=5,nativeControls=path(:,5);end
path=CM_EnsurePath4(path,1);
metrics=ComputePathMetrics(path,scenario,cfg);
if isempty(path)
    endpointError=inf; headingError=inf;
else
    endpointError=norm(path(end,1:2)-scenario.qGoal(1:2));
    headingError=abs(WrapToPiLocal(path(end,3)-scenario.qGoal(3)));
end
result.method=method; result.finalPath=path; result.metrics=metrics;
if ~isempty(nativeControls),result.finalPath=path(:,1:5);end
result.elapsedTime=elapsed; result.endpointError=endpointError; result.headingError=headingError;
initialOK=~isempty(path)&&norm(path(1,1:2)-scenario.qStart(1:2))<=.04 ...
    &&abs(WrapToPiLocal(path(1,3)-scenario.qStart(3)))<=deg2rad(1);
result.success=initialOK && metrics.minClearance>=cfg.safe.minClearance && endpointError<=0.04 && headingError<=deg2rad(1) ...
    &&metrics.maxCurvature<=1/cfg.vehicle.Rmin+1e-5&&metrics.maxKinematicResidual<=.03&&metrics.stationaryHeadingJump<=1e-7;
result.extra=extra;
end
