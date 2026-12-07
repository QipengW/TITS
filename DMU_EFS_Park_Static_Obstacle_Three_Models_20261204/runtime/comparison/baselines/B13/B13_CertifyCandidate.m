function ok=B13_CertifyCandidate(path,scenario,cfg)
%B13_CERTIFYCANDIDATE Certify geometry, exact body, and bicycle feasibility.
ok=false;
if isempty(path)||size(path,2)<4||any(~isfinite(path(:))),return;end
ds=hypot(diff(path(:,1)),diff(path(:,2)));
dth=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
gear=sign(path(1:end-1,4));gear(gear==0)=1;
if any(abs(2*sin(dth/2))./max(ds,1e-9)>1/cfg.vehicle.Rmin+1e-3),return;end
expected=gear.*ds.*[cos(path(1:end-1,3)+dth/2),sin(path(1:end-1,3)+dth/2)];
err=hypot(diff(path(:,1))-expected(:,1),diff(path(:,2))-expected(:,2));
if any(err(ds>1e-8)./ds(ds>1e-8)>0.03),return;end
if any(CM_ClearanceProfile(path,scenario,cfg)<cfg.safe.minClearance+0.002),return;end
ok=true;
end
