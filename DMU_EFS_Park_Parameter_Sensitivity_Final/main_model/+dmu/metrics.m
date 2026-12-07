function m = metrics(path, scenario, cfg)
%METRICS Physical path statistics. theta is BODY heading, gear is signed.
% Path columns: [rear-axle x, y, body theta, outgoing gear, body kappa].
m = struct('pathLength',inf,'minClearance',-inf,'meanClearance',-inf, ...
    'maxCurvature',inf,'maxCurvatureRate',inf,'gearSwitches',inf, ...
    'terminalPositionError',inf,'terminalHeadingError',inf, ...
    'initialPositionError',inf,'initialHeadingError',inf, ...
    'maxKinematicResidual',inf,'maxCurvatureResidual',inf, ...
    'maxHeadingJump',inf,'sampleCount',0,'stationarySteeringEvents',0, ...
    'stationaryGearEvents',0,'maxStationarySteerChange',0, ...
    'maxStoredCurvature',inf,'maxGeometricCurvature',inf, ...
    'sampledMinClearance',-inf,'clearanceLowerBound',-inf, ...
    'certifiedClearance',false,'clearanceUnresolvedIntervals',0);
if isempty(path) || size(path,2)<5 || any(~isfinite(path(:)))
    return;
end
N=size(path,1);
ds=hypot(diff(path(:,1)),diff(path(:,2)));
dth=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
active=ds>1e-9;
gear=sign(path(1:end-1,4));
m.pathLength=sum(ds);
m.sampleCount=N;
% Certify the entire interpolation between sampled poses. This conservative
% check assumes linear x/y and shortest-angle body-theta interpolation; it
% does not include perception uncertainty or prove an alternative interpolant.
threshold=cfg.safe.clearance;
radius=hypot(max(cfg.vehicle.front,cfg.vehicle.rear),cfg.vehicle.width/2);
maxDepth=14; minStep=1e-3;
if isfield(cfg.validation,'clearanceMaxDepth'), maxDepth=cfg.validation.clearanceMaxDepth; end
if isfield(cfg.validation,'clearanceMinStep'), minStep=cfg.validation.clearanceMinStep; end
clr=zeros(N,1);
for i=1:N, clr(i)=dmu.clearance(path(i,1:3),scenario,cfg); end
sampledMin=min(clr); sumClearance=sum(clr); ccount=N;
lower=sampledMin; certified=all(clr>=threshold); unresolved=0;
for i=1:N-1
    [bound,subMin,extraSum,extraCount,ok,unresolvedCount]=localCertify( ...
        path(i,1:3),path(i+1,1:3),clr(i),clr(i+1),radius, ...
        scenario,cfg,threshold,0,maxDepth,minStep);
    lower=min(lower,bound); sampledMin=min(sampledMin,subMin);
    sumClearance=sumClearance+extraSum; ccount=ccount+extraCount;
    certified=certified && ok; unresolved=unresolved+unresolvedCount;
end
m.minClearance=sampledMin;
m.sampledMinClearance=sampledMin;
m.clearanceLowerBound=lower;
m.certifiedClearance=certified && lower>=threshold;
m.clearanceUnresolvedIntervals=unresolved;
m.meanClearance=sumClearance/ccount;
m.checkedPoseCount=ccount;
m.maxCurvature=max(abs(path(:,5)));
m.maxStoredCurvature=m.maxCurvature;
m.maxGeometricCurvature=0;
m.maxCurvatureRate=0;
m.maxKinematicResidual=0;
m.maxCurvatureResidual=0;
m.maxHeadingJump=0;
if any(active)
    % Reconstruct a circular segment from chord and heading exactly. Treating
    % the chord as arc length falsely rejects legal max-steer primitives.
    bodyK=2*sin(dth(active)/2)./(gear(active).*ds(active));
    m.maxGeometricCurvature=max(abs(bodyK));
    m.maxCurvature=max([m.maxCurvature;abs(bodyK)]);
    % A cusp can change gear while stopped, but heading cannot jump there.
    kMid=(path(1:end-1,5)+path(2:end,5))/2;
    m.maxCurvatureResidual=max(abs(bodyK-kMid(active)));
    headingMid=path(1:end-1,3)+dth/2;
    expected=gear.*ds.*[cos(headingMid),sin(headingMid)];
    residual=hypot(diff(path(:,1))-expected(:,1),diff(path(:,2))-expected(:,2));
    m.maxKinematicResidual=max(residual(active)./ds(active));
    dk=abs(diff(path(:,5)));
    m.maxCurvatureRate=max(dk(active)./ds(active));
end
if any(~active)
    m.maxHeadingJump=max(abs(dth(~active)));
    % Steering may change at a repeated pose while body heading stays fixed.
    % Spatial d(kappa)/ds is undefined there; timeScale checks d(delta)/dt.
    dk=abs(diff(path(:,5))); dg=diff(path(:,4));
    ddelta=abs(diff(atan(cfg.vehicle.wheelbase*path(:,5))));
    m.stationarySteeringEvents=sum(~active & dk>1e-9);
    m.stationaryGearEvents=sum(~active & dg~=0);
    m.maxStationarySteerChange=max(ddelta(~active));
end
outgoing=gear(active);
m.gearSwitches=sum(diff(outgoing)~=0);
m.terminalPositionError=norm(path(end,1:2)-scenario.qGoal(1:2));
m.terminalHeadingError=abs(localWrap(path(end,3)-scenario.qGoal(3)));
m.initialPositionError=norm(path(1,1:2)-scenario.qStart(1:2));
m.initialHeadingError=abs(localWrap(path(1,3)-scenario.qStart(3)));
end

function a=localWrap(a)
a=atan2(sin(a),cos(a));
end

function [lower,sampledMin,extraSum,extraCount,certified,unresolved]=localCertify( ...
    qa,qb,ca,cb,radius,scenario,cfg,threshold,depth,maxDepth,minStep)
% Set distance is 1-Lipschitz under vehicle Hausdorff displacement. Any pose
% on this interpolation is within L/2 of one endpoint's whole footprint.
angle=localWrap(qb(3)-qa(3));
travel=norm(qb(1:2)-qa(1:2))+radius*abs(angle);
lower=max(0,min(ca,cb)-travel/2);
sampledMin=min(ca,cb); extraSum=0; extraCount=0; unresolved=0;
certified=lower>=threshold;
if certified || sampledMin<threshold, return; end
if depth>=maxDepth || travel<=minStep
    % Insufficient evidence is a failed certificate, never silent success.
    unresolved=1; return;
end
mid=[(qa(1:2)+qb(1:2))/2,qa(3)+angle/2];
cm=dmu.clearance(mid,scenario,cfg);
[left,ml,sl,nl,okl,ul]=localCertify(qa,mid,ca,cm,radius, ...
    scenario,cfg,threshold,depth+1,maxDepth,minStep);
[right,mr,sr,nr,okr,ur]=localCertify(mid,qb,cm,cb,radius, ...
    scenario,cfg,threshold,depth+1,maxDepth,minStep);
lower=min(left,right); sampledMin=min([sampledMin,cm,ml,mr]);
extraSum=cm+sl+sr; extraCount=1+nl+nr;
certified=okl && okr; unresolved=ul+ur;
end
