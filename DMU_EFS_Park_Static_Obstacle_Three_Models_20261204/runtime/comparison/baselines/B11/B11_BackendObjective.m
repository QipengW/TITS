function [value,parts]=B11_BackendObjective(path,scenario,cfg)
%B11_BACKENDOBJECTIVE Predeclared length, bending and active-risk objective.
% Fixed point count across candidates makes all terms directly comparable.
ds=hypot(diff(path(:,1)),diff(path(:,2)));
dth=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
kappa=zeros(size(ds));good=ds>1e-9;
kappa(good)=dth(good)./(sign(path(find(good),4)).*ds(good)); %#ok<FNDSB>
clr=CM_ClearanceProfile(path,scenario,cfg);
lengthTerm=sum(ds);
bendingTerm=sum(kappa(good).^2.*ds(good));
riskTerm=sum(exp(-min(clr(1:end-1),clr(2:end))/0.5).*ds);
value=lengthTerm+0.20*bendingTerm+0.30*riskTerm;
parts=struct('length',lengthTerm,'bending',bendingTerm, ...
    'activeRisk',riskTerm,'minClearance',min(clr));
end
