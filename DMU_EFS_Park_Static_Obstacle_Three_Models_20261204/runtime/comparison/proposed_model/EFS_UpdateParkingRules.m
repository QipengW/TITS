function efs = EFS_UpdateParkingRules(efs, xNorm, params, feedback, cfg, mode)
%EFS_UPDATEPARKINGRULES  Density-membership-utility rule evolution.
if nargin < 6
    mode = 'dmu';
end
if strcmpi(mode,'fixed')
    return;
end
info = EFS_RuleActivation(efs, xNorm, cfg);
efs.episode = efs.episode + 1;

createNew = info.bestPsi < cfg.efs.membershipNew && info.novelty > cfg.efs.noveltyNew && numel(efs.rules) < cfg.efs.maxRules;
if createNew
    rule.center = xNorm;
    rule.cov = cfg.efs.cov0*eye(numel(xNorm));
    rule.output = min(max(params, cfg.param.min), cfg.param.max);
    rule.count = 1;
    rule.avgActivation = info.bestPsi;
    rule.utility = localUtility(feedback, cfg);
    rule.createdAt = efs.episode;
    rule.updatedAt = efs.episode;
    efs.rules(end+1) = rule;
else
    idx = info.bestIdx;
    lr = cfg.efs.learningRate;
    oldCenter = efs.rules(idx).center;
    efs.rules(idx).center = (1-lr)*oldCenter + lr*xNorm;
    d = (xNorm-oldCenter)';
    efs.rules(idx).cov = (1-lr)*efs.rules(idx).cov + lr*(d*d' + cfg.efs.covMin*eye(numel(xNorm)));
    efs.rules(idx).output = (1-lr)*efs.rules(idx).output + lr*params;
    efs.rules(idx).count = efs.rules(idx).count + 1;
    efs.rules(idx).avgActivation = 0.95*efs.rules(idx).avgActivation + 0.05*info.bestPsi;
    efs.rules(idx).utility = 0.90*efs.rules(idx).utility + 0.10*localUtility(feedback, cfg);
    efs.rules(idx).updatedAt = efs.episode;
end

% Utility-aware pruning: do not prune the last remaining rule.
if strcmpi(mode,'dmu') && numel(efs.rules) > 1
    keep = true(1,numel(efs.rules));
    for l = 1:numel(efs.rules)
        lowDensity = efs.rules(l).avgActivation < cfg.efs.pruneActivation && efs.rules(l).count > 5;
        lowUtility = efs.rules(l).utility < cfg.efs.pruneUtility;
        if lowDensity && lowUtility
            keep(l) = false;
        end
    end
    if sum(keep) >= 1
        efs.rules = efs.rules(keep);
    end
end
end

function U = localUtility(feedback, cfg)
clearanceGain = (feedback.minClearance - cfg.safe.minClearance)/max(cfg.safe.minClearance,1e-6);
curvPenalty = max(0, feedback.maxCurvatureRate - feedback.params(6));
U = 0.8*double(feedback.safetyAccepted) + 0.5*clearanceGain + 0.3*double(feedback.qpFeasible) - 0.3*curvPenalty;
U = max(min(U,2),-2);
end
