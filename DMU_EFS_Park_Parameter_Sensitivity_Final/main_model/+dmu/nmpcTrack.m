function tracking = nmpcTrack(traj, scenario, cfg)
%NMPCTRACK Local nonlinear MPC, not a reproduction of an external paper.
% State [x y body_theta signed_v steer]; controls [acceleration steerRate].
% fmincon optimizes a short horizon every 0.2 s. The physical plant advances
% at cfg.tracking.dt, with jerk-, speed- and steering-limited actuators.
% Failed optimizations use an explicitly counted feedback fallback interval.
ref=traj.samples;
assert(size(ref,2)==10 && size(ref,1)>=2 && all(isfinite(ref(:))) && all(diff(ref(:,1))>0), ...
    'dmu:nmpcReference','Expected finite, time-ordered 10-column reference.');
if exist('fmincon','file')~=2
    tracking=dmu.track(traj,scenario,cfg);
    tracking.physicalSuccess=tracking.success;
    tracking.metrics.physicalSuccess=tracking.success;
    tracking.success=false; tracking.metrics.success=false;
    tracking.controller='Local NMPC unavailable: entire run used the explicitly labelled feedback fallback';
    tracking.solverStats=struct('available',false,'attempted',0,'converged',0,'failed',0, ...
        'fallbackIntervals',1,'fallbackPlantSteps',size(tracking.samples,1),'nmpcOnly',false, ...
        'allSolved',false,'exitFlags',[],'solveSeconds',[],'failureMessages',{{'fmincon is unavailable'}});
    return;
end
dt=cfg.tracking.dt; controlDt=0.20; horizon=6; maxIterations=100;
if isfield(cfg,'nmpc')
    if isfield(cfg.nmpc,'controlDt'), controlDt=cfg.nmpc.controlDt; end
    if isfield(cfg.nmpc,'horizon'), horizon=cfg.nmpc.horizon; end
    if isfield(cfg.nmpc,'maxIterations'), maxIterations=cfg.nmpc.maxIterations; end
end
holdSteps=max(1,round(controlDt/dt)); controlDt=holdSteps*dt;
assert(horizon>=2 && horizon==round(horizon) && dt>0);
L=cfg.vehicle.wheelbase; T=ref(end,1);
positionTol=0.08; headingTol=deg2rad(2); shiftSpeedTol=0.01;
if isfield(cfg.tracking,'positionTol'), positionTol=cfg.tracking.positionTol; end
if isfield(cfg.tracking,'headingTol'), headingTol=cfg.tracking.headingTol; end
if isfield(cfg.tracking,'shiftSpeedTol'), shiftSpeedTol=cfg.tracking.shiftSpeedTol; end
initialError=[0.015,-0.015,deg2rad(0.3)];
if isfield(cfg.tracking,'initialError'), initialError=cfg.tracking.initialError; end
state=[ref(1,2:4)+initialError,0,atan(L*ref(1,6))];
acceleration=0; previousInput=[0,0]; command=[0,0]; fallbackNow=false;
reference=[ref(:,2:3),unwrap(ref(:,4)),ref(:,5:10)];
maxSteps=ceil(max(T+3,cfg.tracking.maxTimeFactor*T)/dt)+1;
records=zeros(maxSteps,12); refRecords=zeros(maxSteps,10); controlLog=zeros(maxSteps,3);
maxSolves=ceil(maxSteps/holdSteps);
exitFlags=zeros(maxSolves,1); solveSeconds=zeros(maxSolves,1); iterations=zeros(maxSolves,1);
violations=nan(maxSolves,1); fallbackFlags=false(maxSolves,1);
failures=cell(0,1); attempts=0; solved=0; fallbackSteps=0; warm=[];
lb=repmat([-cfg.limits.maxAccel;-cfg.limits.maxSteerRate],horizon,1);
ub=-lb;
solverOptions=optimoptions('fmincon','Algorithm','sqp','Display','off', ...
    'MaxIterations',maxIterations,'MaxFunctionEvaluations',5000, ...
    'OptimalityTolerance',3e-3,'ConstraintTolerance',1e-6,'StepTolerance',1e-5, ...
    'FiniteDifferenceType','central','FiniteDifferenceStepSize',1e-4);
for n=1:maxSteps
    t=(n-1)*dt;
    ri=sampleReference(t,ref,reference);
    xy=state(1:2)-ri(2:3);
    tangent=[cos(ri(4)),sin(ri(4))]; normal=[-sin(ri(4)),cos(ri(4))];
    eLong=dot(xy,tangent); eLat=dot(xy,normal); eHeading=wrap(state(3)-ri(4));
    records(n,:)=[t,state(1:3),state(4),state(5),acceleration,eLat,eHeading,norm(xy),eLong,ri(9)];
    refRecords(n,:)=ri;
    if t>=T+0.5 && abs(state(4))<0.01 && norm(state(1:2)-scenario.qGoal(1:2))<=positionTol && ...
            abs(wrap(state(3)-scenario.qGoal(3)))<=headingTol
        break;
    end
    if mod(n-1,holdSteps)==0
        attempts=attempts+1;
        futureTimes=t+(1:horizon)'*controlDt;
        horizonRef=sampleReference(futureTimes,ref,reference);
        if isempty(warm)
            guess=zeros(horizon,2); delta=state(5);
            for h=1:horizon
                guess(h,1)=horizonRef(h,7);
                desired=atan(L*horizonRef(h,6));
                guess(h,2)=(desired-delta)/controlDt; delta=desired;
            end
        else
            guess=[warm(2:end,:);warm(end,:)];
        end
        z0=reshape(guess',[],1); z0=min(max(z0,lb),ub);
        initialState=state; initialAcceleration=acceleration;
        startSolve=tic; flag=-999; solution=[]; solverOutput=struct('iterations',0);
        message=''; violation=inf;
        try
            objective=@(z) objectiveValue(z,initialState,initialAcceleration,previousInput,horizonRef,cfg,dt,holdSteps);
            constraints=@(z) stateConstraints(z,initialState,initialAcceleration,horizonRef,cfg,dt,holdSteps);
            [solution,~,flag,solverOutput]=fmincon(objective,z0,[],[],[],[],lb,ub,constraints,solverOptions);
            if ~isempty(solution) && all(isfinite(solution))
                [c,ceq]=constraints(solution);
                violation=max([0;c(:);abs(ceq(:))]);
            end
            if flag<=0, message=solverOutput.message; end
        catch ME
            message=[ME.identifier ': ' ME.message];
        end
        solveSeconds(attempts)=toc(startSolve); exitFlags(attempts)=flag;
        iterations(attempts)=solverOutput.iterations; violations(attempts)=violation;
        accepted=flag>0 && ~isempty(solution) && all(isfinite(solution)) && violation<=1e-5;
        if accepted
            warm=reshape(solution,2,[])'; command=warm(1,:);
            solved=solved+1; fallbackNow=false;
        else
            fallbackNow=true; fallbackFlags(attempts)=true;
            % A feasible but unfinished solve is NOT accepted as NMPC. Its
            % candidate is only a useful next-interval initial guess; the
            % current interval still executes and reports feedback fallback.
            if ~isempty(solution) && all(isfinite(solution)) && violation<=1e-5
                warm=reshape(solution,2,[])';
            else
                warm=[];
            end
            if isempty(message), message=sprintf('Rejected optimization: exitflag=%g, violation=%g',flag,violation); end
            failures{end+1,1}=message; %#ok<AGROW>
        end
    end
    if fallbackNow
        command=feedbackCommand(state,acceleration,ri,cfg,dt,T,t);
        fallbackSteps=fallbackSteps+1;
    end
    controlLog(n,:)=[command,double(fallbackNow)];
    [state,acceleration]=plantStep(state,acceleration,command,cfg,dt);
    previousInput=command;
end
records=records(1:n,:); refRecords=refRecords(1:n,:); controlLog=controlLog(1:n,:);
gear=sign(records(:,5)); stopped=abs(records(:,5))<1e-6;
gear(stopped)=records(stopped,12);
actualPath=[records(:,2:4),gear,tan(records(:,6))/L];
pm=dmu.metrics(actualPath,scenario,cfg);
m=struct('rmsPositionError',sqrt(mean(records(:,10).^2)), ...
    'maxPositionError',max(records(:,10)),'rmsLateralError',sqrt(mean(records(:,8).^2)), ...
    'maxLateralError',max(abs(records(:,8))),'rmsHeadingError',sqrt(mean(records(:,9).^2)), ...
    'maxHeadingError',max(abs(records(:,9))),'terminalPositionError',pm.terminalPositionError, ...
    'terminalHeadingError',pm.terminalHeadingError,'minClearance',pm.minClearance, ...
    'maxSpeed',max(abs(records(:,5))),'maxAccel',max(abs(records(:,7))), ...
    'maxJerk',max([0;abs(diff(records(:,7)))/dt]), ...
    'maxSteerRate',max([0;abs(diff(records(:,6)))/dt]), ...
    'maxSteer',max(abs(records(:,6))),'finalSpeed',abs(records(end,5)));
switchRows=find(diff(refRecords(:,9))~=0)+1;
m.maxGearSwitchSpeed=0;
if ~isempty(switchRows)
    ids=unique([switchRows;switchRows-1]); m.maxGearSwitchSpeed=max(abs(records(ids,5)));
end
m.maxSpeedAtGearChange=m.maxGearSwitchSpeed;
m.shiftSpeedTol=shiftSpeedTol;
m.gearStopOK=m.maxSpeedAtGearChange<=shiftSpeedTol;
m.sampledMinClearance=NaN; m.clearanceLowerBound=NaN; m.certifiedClearance=false;
if isfield(pm,'sampledMinClearance'), m.sampledMinClearance=pm.sampledMinClearance; end
if isfield(pm,'clearanceLowerBound'), m.clearanceLowerBound=pm.clearanceLowerBound; end
if isfield(pm,'certifiedClearance'), m.certifiedClearance=pm.certifiedClearance; end
m.collisionFree=m.certifiedClearance && m.clearanceLowerBound>=cfg.safe.clearance-1e-7;
m.actuatorLimitsOK=m.maxSpeed<=cfg.limits.maxSpeed+1e-8 && m.maxAccel<=cfg.limits.maxAccel+1e-8 && ...
    m.maxJerk<=cfg.limits.maxJerk+1e-8 && m.maxSteer<=cfg.vehicle.maxSteer+1e-8 && ...
    m.maxSteerRate<=cfg.limits.maxSteerRate+1e-8;
m.physicalSuccess=m.collisionFree && m.actuatorLimitsOK && m.gearStopOK && ...
    m.terminalPositionError<=positionTol && m.terminalHeadingError<=headingTol && m.finalSpeed<0.02;
allSolved=attempts>0 && solved==attempts;
m.success=m.physicalSuccess && allSolved;
stats=struct('available',true,'attempted',attempts,'converged',solved,'failed',attempts-solved, ...
    'fallbackIntervals',sum(fallbackFlags(1:attempts)),'fallbackPlantSteps',fallbackSteps, ...
    'allSolved',allSolved,'nmpcOnly',allSolved,'horizon',horizon,'controlDt',controlDt,'plantDt',dt, ...
    'maxIterations',maxIterations,'optimalityTolerance',3e-3,'finiteDifferenceStepSize',1e-4, ...
    'exitFlags',exitFlags(1:attempts),'iterations',iterations(1:attempts), ...
    'constraintViolations',violations(1:attempts),'solveSeconds',solveSeconds(1:attempts), ...
    'meanSolveSeconds',mean(solveSeconds(1:attempts)),'maxSolveSeconds',max([0;solveSeconds(1:attempts)]), ...
    'failureMessages',{failures});
tracking=struct('samples',records,'reference',refRecords,'metrics',m,'success',m.success, ...
    'physicalSuccess',m.physicalSuccess,'solverStats',stats,'controls',controlLog,'initialError',initialError);
tracking.columns={'t','x','y','theta','v','steer','a','lateralError','headingError','positionError','longitudinalError','referenceGear'};
tracking.controlColumns={'targetAcceleration','steeringRate','feedbackFallback'};
tracking.controller=sprintf('Local fmincon NMPC, N=%d, update %.2f s; %d explicitly counted fallback intervals', ...
    horizon,controlDt,stats.fallbackIntervals);
tracking.reproductionNote='Local Reverse-HA + NMPC comparison; not an exact reproduction of an external paper.';
end

function value=objectiveValue(z,state,aPrevious,uPrevious,ref,cfg,dt,substeps)
u=reshape(z,2,[])'; predicted=predict(state,aPrevious,u,cfg,dt,substeps);
xy=predicted(:,1:2)-ref(:,2:3);
co=cos(ref(:,4)); si=sin(ref(:,4));
along=xy(:,1).*co+xy(:,2).*si; lateral=-xy(:,1).*si+xy(:,2).*co;
heading=wrap(predicted(:,3)-ref(:,4)); speed=predicted(:,4)-ref(:,5);
steer=predicted(:,5)-atan(cfg.vehicle.wheelbase*ref(:,6));
stage=12*along.^2+80*lateral.^2+25*heading.^2+12*speed.^2+2*steer.^2;
du=diff([uPrevious;u],1,1);
value=sum(stage)+3*stage(end)+sum(0.05*u(:,1).^2+0.04*u(:,2).^2)+ ...
    sum(0.3*du(:,1).^2+0.1*du(:,2).^2);
end

function [c,ceq]=stateConstraints(z,state,aPrevious,ref,cfg,dt,substeps)
u=reshape(z,2,[])'; states=predict(state,aPrevious,u,cfg,dt,substeps);
% Two-sided smooth inequalities avoid an artificial abs() kink at v=0 and
% delta=0, exactly where parking repeatedly starts, stops and changes gear.
c=[states(:,4)-cfg.limits.maxSpeed;-states(:,4)-cfg.limits.maxSpeed; ...
    states(:,5)-cfg.vehicle.maxSteer;-states(:,5)-cfg.vehicle.maxSteer];
% Signed reference naturally handles reverse driving. A small tolerance lets
% the physically integrated speed settle at a prescribed gear-change stop.
moving=abs(ref(:,5))>1e-6;
c=[c;-ref(moving,9).*states(moving,4)-0.01];
waiting=~moving;
stopTol=0.01;
if isfield(cfg.tracking,'shiftSpeedTol'), stopTol=cfg.tracking.shiftSpeedTol; end
if any(waiting), c=[c;states(waiting,4)-0.5*stopTol;-states(waiting,4)-0.5*stopTol]; end
ceq=[];
end

function states=predict(state,aPrevious,u,cfg,dt,substeps)
states=zeros(size(u,1),5); a=aPrevious;
for k=1:size(u,1)
    for j=1:substeps
        [state,a]=plantStep(state,a,u(k,:),cfg,dt);
    end
    states(k,:)=state;
end
end

function [next,a]=plantStep(state,aPrevious,u,cfg,dt)
% The prediction model and the executed plant share actuator dynamics.
jerk=cfg.limits.maxJerk; v=state(4); delta=state(5);
aLow=max(-cfg.limits.maxAccel,aPrevious-jerk*dt);
aHigh=min(cfg.limits.maxAccel,aPrevious+jerk*dt);
reservePlus=max(0,cfg.limits.maxSpeed-v); reserveMinus=max(0,cfg.limits.maxSpeed+v);
positiveBarrier=jerk*(sqrt((1.5*dt)^2+2*reservePlus/jerk)-1.5*dt);
negativeBarrier=-jerk*(sqrt((1.5*dt)^2+2*reserveMinus/jerk)-1.5*dt);
lower=max(aLow,negativeBarrier); upper=min(aHigh,positiveBarrier);
if lower<=upper, a=max(lower,min(upper,u(1))); else, a=max(aLow,min(aHigh,u(1))); end
newV=v+a*dt;
rate=max(-cfg.limits.maxSteerRate,min(cfg.limits.maxSteerRate,u(2)));
newDelta=max(-cfg.vehicle.maxSteer,min(cfg.vehicle.maxSteer,delta+dt*rate));
distance=(v+newV)*dt/2; curvature=tan((delta+newDelta)/2)/cfg.vehicle.wheelbase;
theta=state(3); newTheta=theta+distance*curvature;
next=state;
if abs(curvature)<1e-10
    next(1:2)=state(1:2)+distance*[cos(theta),sin(theta)];
else
    next(1)=state(1)+(sin(newTheta)-sin(theta))/curvature;
    next(2)=state(2)+(cos(theta)-cos(newTheta))/curvature;
end
next(3)=wrap(newTheta); next(4)=newV; next(5)=newDelta;
end

function command=feedbackCommand(state,aPrevious,ri,cfg,dt,T,t) %#ok<INUSD>
xy=state(1:2)-ri(2:3);
along=dot(xy,[cos(ri(4)),sin(ri(4))]); lateral=dot(xy,[-sin(ri(4)),cos(ri(4))]);
g=ri(9); if abs(state(4))>0.03, feedbackGear=sign(state(4)); else, feedbackGear=g; end
kappa=ri(6)-1.15*lateral-2.15*feedbackGear*wrap(state(3)-ri(4));
targetSteer=max(-cfg.vehicle.maxSteer,min(cfg.vehicle.maxSteer,atan(cfg.vehicle.wheelbase*kappa)));
targetSpeed=g*max(0,min(cfg.limits.maxSpeed,g*(ri(5)-1.25*along)));
if t<=T && abs(ri(5))<1e-10, targetSpeed=0; end
if t>T && norm(xy)<0.08, targetSpeed=0; end
a=ri(7)+2.2*(targetSpeed-state(4));
command=[max(-cfg.limits.maxAccel,min(cfg.limits.maxAccel,a)), ...
    max(-cfg.limits.maxSteerRate,min(cfg.limits.maxSteerRate,(targetSteer-state(5))/dt))];
end

function out=sampleReference(times,original,continuous)
times=times(:); T=original(end,1); query=min(max(times,original(1,1)),T);
data=interp1(original(:,1),continuous,query,'linear');
out=[times,data(:,1:2),wrap(data(:,3)),data(:,4:end)];
% interp1 previous preserves the discrete reference gear through dwell time.
out(:,9)=interp1(original(:,1),original(:,9),query,'previous');
after=times>T; out(after,5)=0; out(after,7:8)=0;
end

function angle=wrap(angle)
angle=atan2(sin(angle),cos(angle));
end
