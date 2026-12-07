function efs = efsInit(cfg)
%EFSINIT Initialize an evolving local rule model with explicit sufficient stats.
o=dmu.efsOptions(cfg);
[~,p]=dmu.efsParameterPolicy([],cfg,0);
rule.center=0.5*ones(1,8);
rule.cov=o.covariance*eye(8);
rule.output=p.vector;
rule.count=1;
rule.activationEMA=0;
rule.utility=0;
rule.createdAt=0;
rule.lastUsed=0;
rule.successCount=0;
rule.baselineCount=0;
efs.rules=rule;
efs.episode=0;
efs.featureDim=8;
efs.parameterNames=p.names;
efs.streamCount=0;
efs.streamMean=zeros(1,8);
efs.streamM2=zeros(1,8);
efs.totalCreated=0;
efs.totalMerged=0;
efs.totalPruned=0;
efs.label='Local density-membership-utility evolving fuzzy model';
efs.defsLabel='Paper-inspired local DEFS comparator; not an exact reproduction';
end
