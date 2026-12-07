function metrics=ComputePathMetrics(path,scenario,cfg)
% Native pose statistics use body heading and outgoing gear, not planar
% gradient curvature, which is undefined at cusps/repeated steering poses.
metrics=struct('pathLength',inf,'minClearance',-inf,'meanClearance',-inf, ...
 'maxCurvature',inf,'maxCurvatureRate',inf,'gearSwitches',inf,'maxKinematicResidual',inf,'stationaryHeadingJump',inf);
if size(path,1)<2||size(path,2)<4||any(~isfinite(path(:))),return;end
D=diff(path(:,1:2));ds=hypot(D(:,1),D(:,2));dh=WrapToPiLocal(diff(path(:,3)));active=ds>1e-9;
g=sign(path(1:end-1,4));g(g==0)=1;k=zeros(size(ds));
k(active)=2*sin(dh(active)/2)./(g(active).*ds(active));
metrics.pathLength=sum(ds);clr=CM_ClearanceProfile(path,scenario,cfg);metrics.minClearance=min(clr);metrics.meanClearance=mean(clr(isfinite(clr)));
metrics.maxCurvature=max([0;abs(k(active))]);stored=[k;k(end)];
if size(path,2)>=5,stored=path(:,5);metrics.maxCurvature=max(metrics.maxCurvature,max(abs(stored)));end
rate=abs(diff(stored));metrics.maxCurvatureRate=max([0;rate(active)./ds(active)]);
mid=path(1:end-1,3)+dh/2;expected=g.*ds.*[cos(mid),sin(mid)];res=sqrt(sum((D-expected).^2,2));
metrics.maxKinematicResidual=max([0;res(active)./ds(active)]);metrics.stationaryHeadingJump=max([0;abs(dh(~active))]);
sg=sign(path(:,4));sg=sg(sg~=0);metrics.gearSwitches=sum(diff(sg)~=0);
end
