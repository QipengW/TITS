function [params, info] = EFS_PredictParkingParams(efs, xNorm, cfg, mode)
%EFS_PREDICTPARKINGPARAMS  Infer adaptive planner/optimizer parameters.
if nargin < 4
    mode = 'dmu';
end
info = EFS_RuleActivation(efs, xNorm, cfg);

switch lower(mode)
    case 'fixed'
        params = cfg.param.default;
    case 'gaussian'
        params = zeros(1,numel(cfg.param.default));
        for l = 1:numel(efs.rules)
            params = params + info.omega(l)*efs.rules(l).output;
        end
    case 'density'
        riskGain = 1 + 0.35*info.novelty;
        params = cfg.param.default;
        params(1) = params(1)*riskGain;
        params(5) = params(5)*riskGain;
        params(6) = params(6)/riskGain;
        params(8) = params(8)/riskGain;
    otherwise % 'dmu'
        params = zeros(1,numel(cfg.param.default));
        for l = 1:numel(efs.rules)
            utilityBoost = 1 + 0.08*max(efs.rules(l).utility,0);
            params = params + info.omega(l)*(efs.rules(l).output*utilityBoost);
        end
        % Safety-oriented density novelty adjustment.
        params(1) = params(1)*(1 + 0.30*info.novelty); % risk weight
        params(5) = params(5)*(1 + 0.25*info.novelty); % corridor margin
        params(6) = params(6)/(1 + 0.15*info.novelty); % curvature-rate bound
        params(8) = params(8)/(1 + 0.10*info.novelty); % velocity upper bound
end
params = min(max(params, cfg.param.min), cfg.param.max);
info.params = params;
end
