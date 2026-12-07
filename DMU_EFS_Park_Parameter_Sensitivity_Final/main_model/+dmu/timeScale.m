function traj = timeScale(path, cfg, params)
%TIMESCALE Signed minimum-jerk moving segments and stationary steering events.
% Columns: [t x y body_theta signed_v body_kappa signed_a signed_jerk gear s].
% A repeated pose is an explicit stop: kappa and gear may change while theta
% remains fixed. Moving d(kappa)/ds and stationary d(delta)/dt are separate.
% Limits are met by stretching TIME, never by clipping velocity afterwards.
if nargin<3 || isempty(params), params=struct(); end
assert(size(path,2)==5 && size(path,1)>=2 && all(isfinite(path(:))), ...
    'dmu:timeScale:invalidPath','Expected a finite N-by-5 path.');
assert(all(abs(path(:,4))==1),'dmu:timeScale:invalidGear','Gear must be +1 or -1.');
dt=cfg.time.dt; L=cfg.vehicle.wheelbase;
vmax=cfg.limits.maxSpeed;
if isfield(params,'vMax'), vmax=min(vmax,params.vMax); end
assert(vmax>0 && cfg.limits.maxAccel>0 && cfg.limits.maxJerk>0 && cfg.limits.maxSteerRate>0);
edgeS=hypot(diff(path(:,1)),diff(path(:,2)));
zero=edgeS<=1e-9;
dtheta=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
assert(all(abs(dtheta(zero))<1e-7),'dmu:timeScale:stationaryHeadingJump', ...
    'A stationary steering event cannot change the vehicle body heading.');
physicalKappa=min(cfg.limits.maxCurvature,tan(cfg.vehicle.maxSteer)/L);
assert(all(abs(path(:,5))<=physicalKappa+1e-10), ...
    'dmu:timeScale:steeringLimit','Path curvature exceeds the physical steering limit.');
data=[0,path(1,1:3),0,path(1,5),0,0,path(1,4),0];
segments=struct('gear',{},'firstPathRow',{},'lastPathRow',{}, ...
    'startTime',{},'endTime',{},'duration',{},'length',{},'peakSpeedBound',{}, ...
    'peakAccelBound',{},'peakJerkBound',{},'peakSteerRateBound',{});
events=struct('firstPathRow',{},'lastPathRow',{},'startTime',{},'endTime',{}, ...
    'oldGear',{},'newGear',{},'oldSteer',{},'newSteer',{},'peakSteerRateBound',{});
cuspRows=[]; stopRows=[]; globalS=0; i=1;
while i<size(path,1)
    if zero(i)
        % Keep BOTH states of an explicit stationary event. In particular,
        % do not overwrite the incoming segment's kappa with the next one.
        old=data(end,:); new=path(i+1,:);
        stopRows(end+1,1)=size(data,1); %#ok<AGROW>
        if old(9)~=new(4), cuspRows(end+1,1)=size(data,1); end %#ok<AGROW>
        [holdRows,event]=localDwell(old,new,cfg,i,i+1);
        data=[data;holdRows]; events(end+1)=event; %#ok<AGROW>
        i=i+1;
        continue;
    end
    gear=path(i,4);
    j=i;
    while j<size(path,1) && ~zero(j) && path(j,4)==gear
        j=j+1;
    end
    % A gear cusp represented by one shared pose is still supported. Add a
    % stop interval before the next moving segment, as for explicit events.
    if data(end,9)~=gear || abs(data(end,6)-path(i,5))>1e-9
        old=data(end,:);
        stopRows(end+1,1)=size(data,1); %#ok<AGROW>
        if old(9)~=gear, cuspRows(end+1,1)=size(data,1); end %#ok<AGROW>
        [holdRows,event]=localDwell(old,path(i,:),cfg,i,i);
        data=[data;holdRows]; events(end+1)=event; %#ok<AGROW>
    end
    rows=i:j; p=path(rows,:);
    s=[0;cumsum(hypot(diff(p(:,1)),diff(p(:,2))))]; S=s(end);
    steeringSlope=L*max(abs(diff(p(:,5)))./diff(s));
    T=max([dt,1.875*S/vmax, ...
        sqrt((10/sqrt(3))*S/cfg.limits.maxAccel), ...
        (60*S/cfg.limits.maxJerk)^(1/3), ...
        1.875*S*steeringSlope/cfg.limits.maxSteerRate]);
    T=ceil(1.015*T/dt)*dt;
    t=(0:round(T/dt))'*dt; tau=t/T;
    sr=S*(10*tau.^3-15*tau.^4+6*tau.^5);
    speed=S/T*(30*tau.^2-60*tau.^3+30*tau.^4);
    accel=S/T^2*(60*tau-180*tau.^2+120*tau.^3);
    jerk=S/T^3*(60-360*tau+360*tau.^2);
    sr(1)=0; sr(end)=S; speed([1,end])=0; accel([1,end])=0;
    xy=interp1(s,p(:,1:2),sr,'linear');
    theta=interp1(s,unwrap(p(:,3)),sr,'linear');
    kappa=interp1(s,p(:,5),sr,'linear');
    globalTime=data(end,1);
    block=[globalTime+t,xy,atan2(sin(theta),cos(theta)), ...
        gear*speed,kappa,gear*accel,gear*jerk,repmat(gear,numel(t),1),globalS+sr];
    % The existing row is the exact segment start with v=a=0. Replace its
    % jerk by the right-hand value without adding duplicate time.
    data(end,:)=block(1,:);
    data=[data;block(2:end,:)]; %#ok<AGROW>
    segments(end+1)=struct('gear',gear,'firstPathRow',i,'lastPathRow',j, ...
        'startTime',globalTime,'endTime',globalTime+T,'duration',T,'length',S, ...
        'peakSpeedBound',1.875*S/T,'peakAccelBound',(10/sqrt(3))*S/T^2, ...
        'peakJerkBound',60*S/T^3,'peakSteerRateBound',steeringSlope*1.875*S/T); %#ok<AGROW>
    globalS=globalS+S;
    i=j;
end
traj=struct();
traj.samples=data;
traj.columns={'t','x','y','theta','v','kappa','a','jerk','gear','s'};
traj.segments=segments;
traj.stationaryEvents=events;
traj.stationaryStopEvents=numel(events);
traj.stationarySteeringEvents=sum(abs([events.newSteer]-[events.oldSteer])>1e-9);
traj.cuspRows=unique(cuspRows);
traj.stopRows=unique(stopRows);
traj.duration=data(end,1);
traj.pathLength=globalS;
if isempty(segments), traj.gearSwitches=0; else, traj.gearSwitches=sum(diff([segments.gear])~=0); end
traj.maxSpeed=max(abs(data(:,5)));
traj.maxAccel=max(abs(data(:,7)));
traj.maxJerk=max(abs(data(:,8)));
traj.maxSteerRate=max(abs(diff(atan(L*data(:,6)))./diff(data(:,1))));
traj.integratedDistance=trapz(data(:,1),abs(data(:,5)));
traj.distanceIntegrationError=abs(traj.integratedDistance-globalS);
traj.limitsOK=traj.maxSpeed<=vmax+1e-8 && traj.maxAccel<=cfg.limits.maxAccel+1e-8 && ...
    traj.maxJerk<=cfg.limits.maxJerk+1e-8 && traj.maxSteerRate<=cfg.limits.maxSteerRate+1e-6;
traj.cuspStopOK=isempty(traj.cuspRows) || all(abs(data(traj.cuspRows,5))<1e-12);
traj.stationaryStopOK=isempty(traj.stopRows) || all(abs(data(traj.stopRows,5))<1e-12);
traj.method='Per-gear quintic minimum-jerk motion plus rate-limited stationary steering';
end

function [rows,event]=localDwell(old,new,cfg,first,last)
dt=cfg.time.dt; L=cfg.vehicle.wheelbase;
delta0=atan(L*old(6)); delta1=atan(L*new(5));
dwell=0.75;
if isfield(cfg.time,'switchDwell'), dwell=cfg.time.switchDwell; end
dwell=max(dwell,1.015*1.875*abs(delta1-delta0)/cfg.limits.maxSteerRate);
dwell=ceil(max(dt,dwell)/dt)*dt;
t=(1:round(dwell/dt))'*dt;
u=t/dwell; blend=10*u.^3-15*u.^4+6*u.^5;
delta=delta0+(delta1-delta0)*blend;
rows=repmat(old,numel(t),1);
rows(:,1)=old(1)+t;
rows(:,2:4)=repmat(new(1:3),numel(t),1);
rows(:,5)=0; rows(:,7:8)=0;
rows(:,6)=tan(delta)/L; rows(:,9)=new(4);
rows(end,6)=new(5);
event=struct('firstPathRow',first,'lastPathRow',last,'startTime',old(1), ...
    'endTime',old(1)+dwell,'oldGear',old(9),'newGear',new(4), ...
    'oldSteer',delta0,'newSteer',delta1, ...
    'peakSteerRateBound',1.875*abs(delta1-delta0)/dwell);
end
