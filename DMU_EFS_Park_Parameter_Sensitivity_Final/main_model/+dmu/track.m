function tracking = track(traj, scenario, cfg)
%TRACK Closed-loop rear-axle bicycle simulation, including reverse motion.
% Steering = curvature feedforward + lateral/body-heading feedback.
% Speed uses position/speed feedback and acceleration/jerk actuator limits.
ref=traj.samples;
assert(size(ref,2)==10 && size(ref,1)>=2 && all(diff(ref(:,1))>0));
dt=cfg.tracking.dt; L=cfg.vehicle.wheelbase;
T=ref(end,1); maxFactor=cfg.tracking.maxTimeFactor;
maxSteps=ceil(max(T+3,maxFactor*T)/dt)+1;
reference=[ref(:,2:3),unwrap(ref(:,4)),ref(:,5:10)];
q=ref(1,2:4);
initialError=[0.015,-0.015,deg2rad(0.3)];
if isfield(cfg.tracking,'initialError'), initialError=cfg.tracking.initialError; end
q=q+initialError;
v=0; acceleration=0; delta=atan(L*ref(1,6));
records=zeros(maxSteps,12); refRecords=zeros(maxSteps,10);
positionTol=0.08; headingTol=deg2rad(2);
shiftSpeedTol=0.01;
if isfield(cfg.tracking,'positionTol'), positionTol=cfg.tracking.positionTol; end
if isfield(cfg.tracking,'headingTol'), headingTol=cfg.tracking.headingTol; end
if isfield(cfg.tracking,'shiftSpeedTol'), shiftSpeedTol=cfg.tracking.shiftSpeedTol; end
for n=1:maxSteps
    t=(n-1)*dt;
    if t<=T
        r=interp1(ref(:,1),reference,t,'linear');
        ri=[t,r(1:2),localWrap(r(3)),r(4:end)];
        % Gear is a discrete state, never an interpolated fractional value.
        old=find(ref(:,1)<=t+1e-10,1,'last'); ri(9)=ref(old,9);
    else
        ri=ref(end,:); ri(1)=t; ri(5)=0; ri(7:8)=0;
    end
    errorXY=q(1:2)-ri(2:3);
    tangent=[cos(ri(4)),sin(ri(4))]; normal=[-sin(ri(4)),cos(ri(4))];
    eLong=dot(errorXY,tangent); eLat=dot(errorXY,normal);
    eHeading=localWrap(q(3)-ri(4));
    g=ri(9);
    if abs(v)>0.03, feedbackGear=sign(v); else, feedbackGear=g; end
    kCommand=ri(6)-1.15*eLat-2.15*feedbackGear*eHeading;
    targetDelta=max(-cfg.vehicle.maxSteer,min(cfg.vehicle.maxSteer,atan(L*kCommand)));
    deltaChange=max(-cfg.limits.maxSteerRate*dt,min(cfg.limits.maxSteerRate*dt,targetDelta-delta));
    nextDelta=delta+deltaChange;
    targetV=ri(5)-1.25*eLong;
    targetV=g*max(0,min(cfg.limits.maxSpeed,g*targetV));
    spatialGuard=isfield(cfg.tracking,'enforceSpatialRate')&&cfg.tracking.enforceSpatialRate;
    steeringHold=spatialGuard&&abs(v)<.0025&&abs(targetDelta-delta)>.02;
    if steeringHold,targetV=0;end
    % During a prescribed stop, brake to standstill; do not silently crawl
    % through a gear-change dwell to chase a position reference.
    if t<=T && abs(ri(5))<1e-10, targetV=0; end
    if t>T && norm(errorXY)<=positionTol, targetV=0; end
    wantedAcceleration=ri(7)+2.2*(targetV-v);
    if steeringHold,wantedAcceleration=-2.2*v;end
    wantedAcceleration=max(-cfg.limits.maxAccel,min(cfg.limits.maxAccel,wantedAcceleration));
    jerkMax=cfg.limits.maxJerk;
    aLow=max(-cfg.limits.maxAccel,acceleration-jerkMax*dt);
    aHigh=min(cfg.limits.maxAccel,acceleration+jerkMax*dt);
    % Reserve the additional speed needed to ramp acceleration back to zero.
    % This speed barrier acts on acceleration BEFORE integration, so no
    % independent velocity clipping can break actuator/time consistency.
    plusReserve=max(0,cfg.limits.maxSpeed-v);
    minusReserve=max(0,cfg.limits.maxSpeed+v);
    positiveBarrier=jerkMax*(sqrt((1.5*dt)^2+2*plusReserve/jerkMax)-1.5*dt);
    negativeBarrier=-jerkMax*(sqrt((1.5*dt)^2+2*minusReserve/jerkMax)-1.5*dt);
    feasibleLow=max(aLow,negativeBarrier);
    feasibleHigh=min(aHigh,positiveBarrier);
    if feasibleLow<=feasibleHigh
        nextAcceleration=max(feasibleLow,min(feasibleHigh,wantedAcceleration));
    else
        % An externally supplied initial state could violate the reserve;
        % keep jerk limits and report the resulting speed-limit violation.
        nextAcceleration=max(aLow,min(aHigh,wantedAcceleration));
    end
    prescribedStop=abs(ri(5))<1e-10||steeringHold;
    if spatialGuard&&prescribedStop&&abs(v/dt)<=jerkMax*dt
        captureAcceleration=-v/dt;
        if captureAcceleration>=feasibleLow&&captureAcceleration<=feasibleHigh
            nextAcceleration=captureAcceleration;
        end
    end
    nextV=v+nextAcceleration*dt;
    if spatialGuard&&prescribedStop&&abs(nextV)<1e-14,nextV=0;end
    predictedDistance=(v+nextV)*dt/2;
    if spatialGuard&&abs(predictedDistance)>1e-9
        currentKappa=tan(delta)/L;proposedKappa=tan(nextDelta)/L;
        allowed=cfg.limits.maxCurvatureRate*abs(predictedDistance);
        nextDelta=atan(L*(currentKappa+max(-allowed,min(allowed,proposedKappa-currentKappa))));
    end
    % Record physical states before advancing, not a perturbed reference.
    records(n,:)=[t,q,v,delta,acceleration,eLat,eHeading,norm(errorXY),eLong,g];
    refRecords(n,:)=ri;
    if t>=T+0.5 && abs(v)<0.01 && norm(q(1:2)-scenario.qGoal(1:2))<=positionTol && ...
            abs(localWrap(q(3)-scenario.qGoal(3)))<=headingTol
        break;
    end
    % Constant-average steering and speed over dt, integrated as an arc.
    distance=(v+nextV)*dt/2;
    kappa=tan((delta+nextDelta)/2)/L;
    thetaNext=q(3)+distance*kappa;
    if abs(kappa)<1e-10
        q(1:2)=q(1:2)+distance*[cos(q(3)),sin(q(3))];
    else
        q(1)=q(1)+(sin(thetaNext)-sin(q(3)))/kappa;
        q(2)=q(2)+(cos(q(3))-cos(thetaNext))/kappa;
    end
    q(3)=localWrap(thetaNext);
    v=nextV; acceleration=nextAcceleration; delta=nextDelta;
end
records=records(1:n,:); refRecords=refRecords(1:n,:);
physicalGear=sign(records(:,5)); zero=abs(records(:,5))<1e-6;
physicalGear(zero)=records(zero,12);
% Path format requires outgoing displacement gear, not instantaneous speed
% sign at a braking/zero-crossing sample.
displacement=diff(records(:,2:3));
outgoing=sign(sum(displacement.*[cos(records(1:end-1,4)),sin(records(1:end-1,4))],2));
moving=hypot(displacement(:,1),displacement(:,2))>1e-9;
indices=find(moving);physicalGear(indices)=outgoing(indices);
trackedPath=[records(:,2:4),physicalGear,tan(records(:,6))/L];
pm=dmu.metrics(trackedPath,scenario,cfg);
m=struct();
m.rmsPositionError=sqrt(mean(records(:,10).^2));
m.maxPositionError=max(records(:,10));
m.rmsLateralError=sqrt(mean(records(:,8).^2));
m.maxLateralError=max(abs(records(:,8)));
m.rmsHeadingError=sqrt(mean(records(:,9).^2));
m.maxHeadingError=max(abs(records(:,9)));
m.terminalPositionError=pm.terminalPositionError;
m.terminalHeadingError=pm.terminalHeadingError;
m.minClearance=pm.minClearance;
m.sampledMinClearance=pm.sampledMinClearance;
m.clearanceLowerBound=pm.clearanceLowerBound;
m.certifiedClearance=pm.certifiedClearance;
m.maxCurvature=pm.maxCurvature;
m.maxCurvatureRate=pm.maxCurvatureRate;
m.maxKinematicResidual=pm.maxKinematicResidual;
m.maxCurvatureResidual=pm.maxCurvatureResidual;
m.curvatureBoundOK=pm.maxCurvature<=cfg.limits.maxCurvature+1e-5;
m.curvatureRateBoundOK=pm.maxCurvatureRate<=cfg.limits.maxCurvatureRate+1e-4;
m.kinematicResidualOK=pm.maxKinematicResidual<=cfg.validation.kinematicTol;
m.maxSpeed=max(abs(records(:,5)));
m.maxAccel=max(abs(records(:,7)));
m.maxJerk=max(abs(diff(records(:,7)))/dt);
m.maxSteerRate=max(abs(diff(records(:,6)))/dt);
m.maxSteer=max(abs(records(:,6)));
m.finalSpeed=abs(records(end,5));
gearChangeRows=find(diff(records(:,12))~=0)+1;
gearChangeSpeeds=abs(records(gearChangeRows,5));
m.maxSpeedAtGearChange=max([0;gearChangeSpeeds]);
m.shiftSpeedTol=shiftSpeedTol;
m.gearStopOK=m.maxSpeedAtGearChange<=shiftSpeedTol+1e-8;
m.collisionFree=m.certifiedClearance && m.clearanceLowerBound>=cfg.safe.clearance;
m.actuatorLimitsOK=m.maxSpeed<=cfg.limits.maxSpeed+1e-8 && ...
    m.maxAccel<=cfg.limits.maxAccel+1e-8 && m.maxJerk<=cfg.limits.maxJerk+1e-8 && ...
    m.maxSteer<=cfg.vehicle.maxSteer+1e-8 && m.maxSteerRate<=cfg.limits.maxSteerRate+1e-8;
m.success=m.collisionFree && m.actuatorLimitsOK && m.gearStopOK && m.terminalPositionError<=positionTol && ...
    m.terminalHeadingError<=headingTol && m.finalSpeed<0.02;
if isfield(cfg.tracking,'enforceSpatialRate')&&cfg.tracking.enforceSpatialRate
    m.success=m.success&&m.curvatureBoundOK&&m.curvatureRateBoundOK&&m.kinematicResidualOK;
end
tracking=struct('samples',records,'reference',refRecords,'metrics',m,'success',m.success);
tracking.columns={'t','x','y','theta','v','steer','a','lateralError','headingError', ...
    'positionError','longitudinalError','referenceGear'};
tracking.controller='Bicycle plant with curvature feedforward, signed-gear feedback, and rate-limited actuators';
tracking.initialError=initialError;
tracking.gearChangeRows=gearChangeRows;
tracking.gearChangeSpeeds=gearChangeSpeeds;
end

function a=localWrap(a)
a=atan2(sin(a),cos(a));
end
