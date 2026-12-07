function [ok, detail] = validate(path, scenario, cfg, params)
%VALIDATE One acceptance gate shared by raw planning and smoothing.
% Clearance is certified for linear x/y and shortest-angle theta interpolation.
% The certificate does not include perception uncertainty or model mismatch.
if nargin<4 || isempty(params), params=struct(); end
detail=struct('validShape',false,'finite',false,'validGear',false, ...
    'collisionFree',false,'curvatureOK',false,'curvatureRateOK',false, ...
    'kinematicsOK',false,'endpointsOK',false,'boundsOK',false, ...
    'reasons',{{}},'metrics',struct());
ok=false;
detail.validShape=isnumeric(path) && size(path,2)==5 && size(path,1)>=2;
if ~detail.validShape
    detail.reasons={'Path must be a numeric N-by-5 matrix with N>=2.'}; return;
end
detail.finite=all(isfinite(path(:)));
if ~detail.finite
    detail.reasons={'Path contains NaN or Inf.'}; return;
end
detail.validGear=all(abs(abs(path(:,4))-1)<1e-12);
if ~detail.validGear
    detail.reasons={'Every path row must retain an explicit +1/-1 gear.'}; return;
end
m=dmu.metrics(path,scenario,cfg); detail.metrics=m;
kLimit=min(cfg.limits.maxCurvature,tan(cfg.vehicle.maxSteer)/cfg.vehicle.wheelbase);
etaLimit=cfg.limits.maxCurvatureRate;
if isfield(params,'kappaMax'), kLimit=min(kLimit,params.kappaMax); end
if isfield(params,'etaMax'), etaLimit=min(etaLimit,params.etaMax); end
detail.curvatureLimit=kLimit; detail.curvatureRateLimit=etaLimit;
detail.collisionFree=m.certifiedClearance && m.clearanceLowerBound>=cfg.safe.clearance;
% Stored body curvature drives the actual steering command. It must satisfy
% the physical limit strictly, consistently with timeScale. A separate
% small tolerance only covers chord/heading discretization in the geometric
% curvature estimate; it cannot legalize an oversized steering command.
detail.storedCurvatureOK=m.maxStoredCurvature<=kLimit+1e-10;
detail.geometricCurvatureOK=m.maxGeometricCurvature<=kLimit+1e-5;
detail.curvatureOK=detail.storedCurvatureOK && detail.geometricCurvatureOK;
detail.curvatureRateOK=m.maxCurvatureRate<=etaLimit+1e-4;
detail.kinematicsOK=m.maxKinematicResidual<=cfg.validation.kinematicTol && ...
    m.maxCurvatureResidual<=cfg.validation.kinematicTol && m.maxHeadingJump<1e-7;
detail.endpointsOK=m.initialPositionError<=cfg.validation.positionTol && ...
    m.terminalPositionError<=cfg.validation.positionTol && ...
    m.initialHeadingError<=cfg.validation.headingTol && ...
    m.terminalHeadingError<=cfg.validation.headingTol;
detail.boundsOK=true;
if isfield(scenario,'bounds') && numel(scenario.bounds)==4
    b=scenario.bounds;
    detail.boundsOK=all(path(:,1)>=b(1)-1e-8 & path(:,1)<=b(2)+1e-8 & ...
        path(:,2)>=b(3)-1e-8 & path(:,2)<=b(4)+1e-8);
end
checks={'collisionFree','curvatureOK','curvatureRateOK','kinematicsOK','endpointsOK','boundsOK'};
for i=1:numel(checks)
    if ~detail.(checks{i}), detail.reasons{end+1}=checks{i}; end %#ok<AGROW>
end
ok=isempty(detail.reasons);
detail.accepted=ok;
end
