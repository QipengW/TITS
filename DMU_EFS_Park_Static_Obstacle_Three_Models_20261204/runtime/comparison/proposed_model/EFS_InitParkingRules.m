function efs = EFS_InitParkingRules(cfg)
%EFS_INITPARKINGRULES  Initialize the DMU-EFS-Park rule base.
D = numel(cfg.efs.featureMin);
P = numel(cfg.param.default);
rule.center = 0.5*ones(1,D);
rule.cov = cfg.efs.cov0*eye(D);
rule.output = cfg.param.default;
rule.count = 1;
rule.avgActivation = 1;
rule.utility = 0;
rule.createdAt = 1;
rule.updatedAt = 1;
efs.rules = rule;
efs.episode = 1;
efs.paramDim = P;
efs.featureDim = D;
end
