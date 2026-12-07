function [physical,detail]=CM_ExplicitSteeringStops(path,cfg)
%CM_EXPLICITSTEERINGSTOPS Encode finite steering changes as stopped events.
% This is an explicitly disclosed common control adapter for local Nx4
% baseline paths, not an output of the cited baseline algorithms. It never
% changes x, y, or heading and inserts a repeated pose only when a gear or
% steering discontinuity cannot be traversed within the spatial rate bound.
physical=zeros(0,5);
detail=struct('addedStops',0,'steeringStops',0,'gearStops',0, ...
    'maxUnadaptedCurvatureJump',NaN,'reason','');
if ~isnumeric(path)||size(path,2)<4||size(path,1)<2||any(~isfinite(path(:)))
    detail.reason='Invalid Nx4 path';return;
end
dp=diff(path(:,1:2));ds=hypot(dp(:,1),dp(:,2));
indices=find(ds>1e-9);
if isempty(indices),detail.reason='No moving segment';return;end
dtheta=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
if any(ds<=1e-9 & abs(dtheta)>1e-7)
    detail.reason='Stationary body-heading rotation is not a steering event';return;
end
% Explicit physical controls must not be discarded and reconstructed. This
% representation rule applies to every method, and performs no repair.
if size(path,2)>=5
    physical=path(:,1:5);detail.reason='Explicit controls preserved; independent validator decides';return;
end
gear=sign(path(indices,4));gear(gear==0)=1;
% Exact constant-curvature reconstruction from chord and heading, rather
% than treating chord length as arc length at the steering limit.
kappa=2*sin(dtheta(indices)/2)./(gear.*ds(indices));
if any(~isfinite(kappa)),detail.reason='Nonfinite geometric curvature';return;end
if numel(kappa)>1
    detail.maxUnadaptedCurvatureJump=max(abs(diff(kappa)));
else
    detail.maxUnadaptedCurvatureJump=0;
end
physical=[path(indices(1),1:3),gear(1),kappa(1)];
maxRate=cfg.limits.maxCurvatureRate;
tol=cfg.validation.kinematicTol;
for j=1:numel(indices)
    i=indices(j);
    if j>1
        prevK=physical(end,5);prevGear=physical(end,4);
        jump=abs(kappa(j)-prevK);
        % A fixed tolerance on a curvature jump becomes jumpTolerance/ds
        % after normalization and can exceed the validator's rate tolerance.
        % Insert a stop whenever the physical moving-rate cap is exceeded.
        needsSteerStop=jump>maxRate*ds(i) || jump>2*tol-1e-5;
        needsGearStop=gear(j)~=prevGear;
        if needsSteerStop||needsGearStop
            physical(end+1,:)=[path(i,1:3),gear(j),kappa(j)]; %#ok<AGROW>
            detail.addedStops=detail.addedStops+1;
            detail.steeringStops=detail.steeringStops+double(needsSteerStop);
            detail.gearStops=detail.gearStops+double(needsGearStop);
        end
    end
    physical(end+1,:)=[path(i+1,1:3),gear(j),kappa(j)]; %#ok<AGROW>
end
end
