function o = efsOptions(cfg)
%EFSOPTIONS Explicit local-model defaults; cfg.efs can override these fields.
o.featureMin = [0 0 0 0 0 0 3.5 0];
o.featureMax = [1.5 2.5 cfg.limits.maxCurvature 1.2 6 2.5 6.5 12000];
o.riskReverse = [true true false false false false true false];
o.temperature = 1.2;
o.logitClip = 1e-4;
o.covariance = 0.12;
o.covarianceFloor = 0.008;
o.learningRate = 0.12;
o.membershipNew = 0.25;
o.noveltyNew = 0.48;
o.maxRules = 24;
o.mergeDistance = 0.32;
o.mergeOutputDistance = 0.12;
o.pruneActivation = 0.012;
o.pruneUtility = 0.05;
o.preserveUtility = 0.22;
o.minPruneAge = 12;
o.utilityRate = 0.15;
o.utilityWeight = 0.5;
o.activationDecay = 0.97;
o.directionProbe = 0.06;
o.directionGain = 0.45;
o.riskDistance = 0.8;
o.lambdaRisk = 1.0;
o.lambdaMargin = 0.08;
o.lambdaLateral = 0.05;
o.lambdaEta = 0.30;
o.lambdaVelocity = 0.25;
if isfield(cfg,'efs')
    names = fieldnames(cfg.efs);
    for i = 1:numel(names), o.(names{i}) = cfg.efs.(names{i}); end
end
if isfield(cfg,'supervisor') && isfield(cfg.supervisor,'gain')
    o.directionGain=cfg.supervisor.gain;
end
if isfield(cfg.safe,'riskDistance'), o.riskDistance=cfg.safe.riskDistance; end
assert(numel(o.featureMin)==8 && numel(o.featureMax)==8, ...
    'dmu:EFSFeatureBounds','EFS normalization requires eight input dimensions.');
assert(isscalar(o.temperature) && isfinite(o.temperature) && o.temperature>0, ...
    'dmu:RiskTemperature','Risk transport temperature must be positive.');
assert(numel(o.riskReverse)==8 && all(o.featureMax>o.featureMin), ...
    'dmu:RiskNormalization','Risk polarity and normalization bounds are invalid.');
assert(isscalar(o.maxRules) && o.maxRules>=1 && o.maxRules==floor(o.maxRules), ...
    'dmu:EFSRuleBudget','Rule budget must be a positive integer.');
assert(isfinite(o.directionGain) && o.directionGain>=0 && o.directionProbe>0, ...
    'dmu:DirectionField','Direction gain and finite-difference probe are invalid.');
assert(isscalar(o.riskDistance) && isfinite(o.riskDistance) && o.riskDistance>0, ...
    'dmu:ObstacleRiskDistance','Obstacle field decay distance must be positive.');
gains=[o.lambdaRisk,o.lambdaMargin,o.lambdaLateral,o.lambdaEta,o.lambdaVelocity];
assert(all(isfinite(gains)) && all(gains>=0), ...
    'dmu:SupervisorGains','Directional correction gains must be finite and nonnegative.');
end
