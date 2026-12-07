function out=B09_MirroredRSConnect(cfg,scenario,maxSeconds)
%B09_MIRROREDRSCONNECT Enumerate kinematic paths in mirrored target space.
% The virtual scene is reflected over the slot entrance. A path from the
% virtual parked pose toward a virtual lane switch pose is reflected and
% time-reversed into a physical parking motion, then collision-certified.
if nargin<3,maxSeconds=40;end
t0=tic;lineY=0;
out=struct('path',zeros(0,4),'success',false,'candidatesChecked',0, ...
    'mirroredGoal',mirror(scenario.qGoal),'mirrorLineY',lineY, ...
    'switchPose',nan(1,3),'gearSwitches',NaN,'elapsedTime',0, ...
    'reason','No certified mirror candidate');
out.candidateLog=cell(0,9);
out.candidateLogColumns={'SwitchX_m','SwitchY_m','EntryY_m', ...
    'RSIndex','RSLength_m','SampledMinClearance_m','Accepted', ...
    'Reason','Elapsed_s'};
if exist('reedsSheppConnection','class')~=8
    out.reason='Robotics System Toolbox reedsSheppConnection unavailable';return;
end
% The common validator also caps |kappa| at 0.28 1/m, which is marginally
% stricter than the 35-degree steering geometry. Use the stricter radius.
connector=reedsSheppConnection('MinTurningRadius', ...
    max(cfg.vehicle.Rmin,1/cfg.param.default(7))+0.01);
bestCost=inf;
xValues=[6.4,6.8,6.0,7.2,5.6,7.6,5.2,4.8,4.4,4.0];
yValues=unique([1.7,1.85,2.0,2.2,scenario.qStart(2)],'stable');
entryY=[0.55,0.70,0.40];
for sx=xValues
  for sy=yValues
    if toc(t0)>maxSeconds,break;end
    switchPose=[sx,sy,0];
    physicalApproach=CM_HermiteParkingPath([scenario.qStart;switchPose], ...
        max(80,ceil((sx-scenario.qStart(1))/0.045)),1);
    if ~all(CM_ClearanceProfile(physicalApproach,scenario,cfg)>=cfg.safe.minClearance+0.02)
        continue;
    end
    virtualSwitch=mirror(switchPose);
    for ey=entryY
      physicalEntry=[0,ey,pi/2];virtualEntry=mirror(physicalEntry);
      nEntry=max(2,ceil(abs(virtualEntry(2)-out.mirroredGoal(2))/0.04)+1);
      virtualStraight=[zeros(nEntry,1), ...
          linspace(out.mirroredGoal(2),virtualEntry(2),nEntry)', ...
          repmat(virtualEntry(3),nEntry,1)];
      [segments,costs]=connect(connector,virtualEntry,virtualSwitch,'PathSegments','all');
      for j=1:numel(segments)
        if toc(t0)>maxSeconds,break;end
        if ~isfinite(costs(j)) || ~isfinite(segments{j}.Length) || segments{j}.Length<1e-8
            continue;
        end
        out.candidatesChecked=out.candidatesChecked+1;
        ss=segments{j};
        lengths=unique([linspace(0,ss.Length,ceil(ss.Length/0.04)+1), ...
            cumsum(abs(ss.MotionLengths))]);
        lengths=lengths(lengths>=0 & lengths<=ss.Length+1e-8);
        [rsPath,~]=interpolate(ss,lengths);
        if size(rsPath,1)<2,continue;end
        virtualPath=[virtualStraight;rsPath(2:end,:)];
        physical=virtualPath;
        physical(:,2)=2*lineY-virtualPath(:,2);
        physical(:,3)=WrapToPiLocal(-virtualPath(:,3));
        parking=flipud(physical);
        parking(:,4)=inferOutgoingGear(parking);
        % The straight approach ends at the same configuration. Retain one
        % extra row for a stationary gear change at the switching pose.
        path=[physicalApproach;parking];
        [accepted,why,sampledMin]=B09_CertifyPath(path,scenario,cfg);
        out.candidateLog(end+1,:)={sx,sy,ey,j,ss.Length, ...
            sampledMin,accepted,why,toc(t0)}; %#ok<AGROW>
        if ~accepted,continue;end
        switches=sum(diff(sign(path(:,4)))~=0);
        score=sum(hypot(diff(path(:,1)),diff(path(:,2))))+0.5*switches;
        if score<bestCost
            bestCost=score;out.path=path;out.success=true;
            out.switchPose=switchPose;out.gearSwitches=switches;
            out.reason='Certified mirrored kinematic candidate';
        end
      end
    end
  end
end
out.elapsedTime=toc(t0);

    function q=mirror(p)
        q=p;q(:,2)=2*lineY-p(:,2);q(:,3)=WrapToPiLocal(-p(:,3));
    end
    function gear=inferOutgoingGear(p)
        dx=diff(p(:,1:2));dth=atan2(sin(diff(p(:,3))),cos(diff(p(:,3))));
        mid=p(1:end-1,3)+dth/2;
        forward=dx(:,1).*cos(mid)+dx(:,2).*sin(mid);
        gear=[sign(forward);1];
        for k=1:numel(gear)
            if gear(k)==0
                if k>1,gear(k)=gear(k-1);else,gear(k)=1;end
            end
        end
        gear(end)=gear(end-1);
    end
end
