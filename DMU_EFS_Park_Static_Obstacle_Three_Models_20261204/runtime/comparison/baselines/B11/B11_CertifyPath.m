function ok=B11_CertifyPath(path,scenario,cfg)
%B11_CERTIFYPATH Bound body clearance between every two sampled poses.
% Uses the rigid body's 1-Lipschitz set-distance bound under translation
% and rotation, matching the physical interpolation used for auditing.
ok=false;
if size(path,1)<2 || size(path,2)<4 || any(~isfinite(path(:))),return;end
ds=hypot(diff(path(:,1)),diff(path(:,2)));
dth=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
active=ds>1e-9;
gear=sign(path(1:end-1,4));gear(gear==0)=1;
if any(abs(dth(active)./(gear(active).*ds(active)))> ...
        tan(cfg.vehicle.deltaMax)/cfg.vehicle.L+1e-4),return;end
expected=gear.*ds.*[cos(path(1:end-1,3)+dth/2), ...
    sin(path(1:end-1,3)+dth/2)];
res=hypot(diff(path(:,1))-expected(:,1),diff(path(:,2))-expected(:,2));
if any(res(active)./ds(active)>0.028),return;end
if any(abs(dth(~active))>1e-8),return;end
clearance=CM_ClearanceProfile(path,scenario,cfg);
threshold=cfg.safe.minClearance;
if any(clearance<threshold+0.002),return;end
radius=hypot(cfg.vehicle.L+cfg.vehicle.LF,cfg.vehicle.width/2);
for i=1:size(path,1)-1
    if ~intervalOK(path(i,1:3),path(i+1,1:3),clearance(i),clearance(i+1),0)
        return;
    end
end
ok=true;
    function good=intervalOK(a,b,ca,cb,depth)
        delta=atan2(sin(b(3)-a(3)),cos(b(3)-a(3)));
        travel=norm(b(1:2)-a(1:2))+radius*abs(delta);
        if min(ca,cb)-travel/2>=threshold,good=true;return;end
        if min(ca,cb)<threshold || depth>=14 || travel<1e-3
            good=false;return;
        end
        m=[(a(1:2)+b(1:2))/2,a(3)+delta/2];
        cm=ComputeVehicleClearance(m,scenario.obstacles,cfg);
        if cm<threshold,good=false;return;end
        good=intervalOK(a,m,ca,cm,depth+1) && ...
            intervalOK(m,b,cm,cb,depth+1);
    end
end
