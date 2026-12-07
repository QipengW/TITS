function f = riskFeatures(path, scenario, cfg, info)
%RISKFEATURES Fixed eight-dimensional risk evidence from the pilot path.
% [minimum clearance, mean clearance, maximum body curvature, curvature rate,
%  gear changes, bridge error, lane width, expanded search nodes].
if nargin<4, info=struct(); end
o=dmu.efsOptions(cfg);
f=o.featureMax;
f(1:2)=0;
if isfield(scenario,'laneWidth') && isfinite(scenario.laneWidth), f(7)=scenario.laneWidth; end
if isfield(info,'expandedNodes') && isfinite(info.expandedNodes), f(8)=max(0,info.expandedNodes); end
if isfield(info,'bridgeError') && isfinite(info.bridgeError), f(6)=max(0,info.bridgeError); end
if isempty(path) || size(path,2)<5 || any(~isfinite(path(:))), return; end
n=size(path,1); ids=unique(round(linspace(1,n,min(n,120))));
clr=zeros(numel(ids),1);
for j=1:numel(ids), clr(j)=dmu.clearance(path(ids(j),1:3),scenario,cfg); end
clr(isinf(clr) & clr>0)=o.featureMax(2);
clr(~isfinite(clr))=-o.featureMax(2);
f(1)=min(clr); f(2)=mean(clr);
k=path(:,5); f(3)=max(abs(k));
ds=hypot(diff(path(:,1)),diff(path(:,2)));
valid=ds>1e-6 & path(1:end-1,4)==path(2:end,4);
rate=abs(diff(k));
if any(valid), f(4)=max(rate(valid)./ds(valid)); else, f(4)=0; end
gears=sign(path(:,4)); gears=gears(gears~=0);
f(5)=sum(diff(gears)~=0);
if ~isfield(info,'bridgeError')
    f(6)=norm(path(end,1:2)-scenario.qGoal(1:2));
end
f=reshape(f,1,8);
end
