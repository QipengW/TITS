function [p, meta] = efsParameterPolicy(p, cfg, strength)
%EFSPARAMETERPOLICY Bounds and one-sided conservative parameter corrections.
% Objective weights are preferences, never a safety certificate. Geometric and
% dynamic acceptance is checked separately by dmu.validate in the caller.
if nargin<3, strength=0; end
names = {'wRisk','wRef','wSmooth','wJerk','bSafe','etaMax','kappaMax','vMax','bridgeRadius'};
defaults = [2 90 350 2500 cfg.safe.clearance+0.03 ...
    cfg.limits.maxCurvatureRate cfg.limits.maxCurvature cfg.limits.maxSpeed 0.7];
lower = [0.5 20 50 300 cfg.safe.clearance 0.05 ...
    0.55*cfg.limits.maxCurvature 0.15 0.25];
upper = [8 300 2500 15000 cfg.safe.clearance+0.25 ...
    cfg.limits.maxCurvatureRate cfg.limits.maxCurvature cfg.limits.maxSpeed 1.5];
if isfield(cfg,'param')
    if isfield(cfg.param,'default') && isnumeric(cfg.param.default) && numel(cfg.param.default)==9
        defaults=reshape(cfg.param.default,1,9);
    end
end
if nargin<1 || isempty(p), p=struct(); end
v=defaults;
for j=1:9
    if isfield(p,names{j}) && isscalar(p.(names{j})) && isfinite(p.(names{j}))
        v(j)=p.(names{j});
    end
end
v=min(max(v,lower),upper);
before=v;
a=min(max(strength,0),1);
% Changes are one-sided: higher risk/smoothing weights and safety margin;
% lower curvature-rate, curvature and speed limits. Bridge radius and reference
% weight have no proven monotone safety direction and therefore stay unchanged.
v(1)=min(upper(1),v(1)*(1+1.5*a));
v(3)=min(upper(3),v(3)*(1+0.75*a));
v(4)=min(upper(4),v(4)*(1+a));
v(5)=min(upper(5),v(5)+0.12*a);
v(6)=max(lower(6),v(6)/(1+0.8*a));
v(7)=max(lower(7),v(7)/(1+0.08*a));
v(8)=max(lower(8),v(8)/(1+0.6*a));
for j=1:9, p.(names{j})=v(j); end
meta.names=names; meta.defaults=defaults; meta.lower=lower; meta.upper=upper;
meta.vector=v; meta.before=before; meta.strength=a;
meta.safetyDirections=[1 0 1 1 1 -1 -1 -1 0];
end
