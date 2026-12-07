function [ok,reason,sampledMin,witness]=B09_CertifyPath(path,scenario,cfg)
%B09_CERTIFYPATH Continuous body clearance and basic vehicle kinematics.
ok=false;reason='Invalid path';sampledMin=NaN;witness=zeros(0,3);
if size(path,2)<4 || size(path,1)<2 || any(~isfinite(path(:))),return;end
ds=hypot(diff(path(:,1)),diff(path(:,2)));
dth=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
active=ds>1e-9;gear=sign(path(1:end-1,4));gear(gear==0)=1;
if any(abs(2*sin(dth(active)/2)./(gear(active).*ds(active)))> ...
        tan(cfg.vehicle.deltaMax)/cfg.vehicle.L+1e-4)
    reason='Curvature limit';return;
end
expected=gear.*ds.*[cos(path(1:end-1,3)+dth/2), ...
    sin(path(1:end-1,3)+dth/2)];
res=hypot(diff(path(:,1))-expected(:,1),diff(path(:,2))-expected(:,2));
if any(res(active)./ds(active)>0.03)
    reason='Kinematic residual';return;
end
if any(abs(dth(~active))>1e-8)
    reason='Stationary heading jump';return;
end
clr=CM_ClearanceProfile(path,scenario,cfg);
sampledMin=min(clr);
threshold=cfg.safe.minClearance;
if any(clr<threshold)
    reason='Sampled body clearance';return;
end
radius=hypot(cfg.vehicle.L+cfg.vehicle.LF,cfg.vehicle.width/2);
for i=1:size(path,1)-1
    if ~intervalOK(path(i,1:3),path(i+1,1:3),clr(i),clr(i+1),0,0,1,i)
        reason='Continuous body clearance';
        return;
    end
end
ok=true;reason='Accepted';
    function good=intervalOK(a,b,ca,cb,depth,ta,tb,intervalIndex)
        angle=atan2(sin(b(3)-a(3)),cos(b(3)-a(3)));
        travel=norm(b(1:2)-a(1:2))+radius*abs(angle);
        if min(ca,cb)-travel/2>=threshold,good=true;return;end
        if min(ca,cb)<threshold || depth>=14 || travel<1e-3
            recordWitness([(a(1:2)+b(1:2))/2,a(3)+angle/2],intervalIndex,(ta+tb)/2);
            good=false;return;
        end
        m=[(a(1:2)+b(1:2))/2,a(3)+angle/2];
        cm=ComputeVehicleClearance(m,scenario.obstacles,cfg);
        if cm<threshold,recordWitness(m,intervalIndex,(ta+tb)/2);good=false;return;end
        good=intervalOK(a,m,ca,cm,depth+1,ta,(ta+tb)/2,intervalIndex) && ...
            intervalOK(m,b,cm,cb,depth+1,(ta+tb)/2,tb,intervalIndex);
    end
    function recordWitness(pose,intervalIndex,fraction)
        distances=inf(size(scenario.obstacles,1),1);
        for obstacleIndex=1:numel(distances),distances(obstacleIndex)=ComputeVehicleClearance(pose,scenario.obstacles(obstacleIndex,:),cfg);end
        [~,nearest]=min(distances);witness=unique([witness;intervalIndex,nearest,fraction],'rows');
    end
end
