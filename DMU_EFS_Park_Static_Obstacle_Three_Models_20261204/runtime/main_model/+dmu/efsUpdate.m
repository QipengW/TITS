function [efs, info] = efsUpdate(efs, x, params, feedback, cfg, mode)
%EFSUPDATE Grow, learn, merge and prune rules using attributable feedback.
% This is an explicit local implementation. The DEFS mode is paper-inspired,
% not a claimed exact implementation of an external DEFS paper.
if nargin<6, mode='dmu'; end
mode=lower(char(mode));
if strcmp(mode,'no_utility'), mode='woututility'; end
assert(any(strcmp(mode,{'fixed','gaussian','density','defs','dmu','woututility'})), ...
    'dmu:EFSMode','Unknown EFS mode.');
info.created=0; info.merged=0; info.pruned=0;
info.mode=mode; info.baselineAvailable=false;
info.defsIsExactReproduction=false;
info.ruleCount=numel(efs.rules); info.ruleUtilization=0;
info.preservedRare=0; info.correctiveStrength=0; info.score=NaN;
info.targetParams=params; info.feedback=struct();
if strcmp(mode,'fixed')
    info.ruleCount=numel(efs.rules); info.updated=false; return;
end
o=dmu.efsOptions(cfg); x=reshape(x,1,[]);
a=dmu.efsActivation(efs,x,cfg);
efs.episode=efs.episode+1;
efs.streamCount=efs.streamCount+1;
d=x-efs.streamMean;
efs.streamMean=efs.streamMean+d/efs.streamCount;
efs.streamM2=efs.streamM2+d.*(x-efs.streamMean);
weightedSupport=sum(a.membershipWeights.*a.membership);
[score,correction,detail]=localFeedback(feedback,cfg,weightedSupport);
[target,pm]=dmu.efsParameterPolicy(params,cfg,correction);
targetVector=pm.vector;
info.feedback=detail; info.baselineAvailable=detail.baselineAvailable;
info.correctiveStrength=correction; info.targetParams=target;
info.updated=true;
for j=1:numel(efs.rules)
    efs.rules(j).activationEMA=o.activationDecay*efs.rules(j).activationEMA + ...
        (1-o.activationDecay)*a.membershipWeights(j);
end
% Growth combines Gaussian coverage and local density novelty. A bounded rule
% budget is enforced without deleting high-value rare rules to make room.
create=a.bestMembership<o.membershipNew && a.novelty>o.noveltyNew ...
    && numel(efs.rules)<o.maxRules;
if strcmp(mode,'gaussian')
    create=a.bestMembership<o.membershipNew && numel(efs.rules)<o.maxRules;
elseif strcmp(mode,'density')
    create=a.novelty>o.noveltyNew && numel(efs.rules)<o.maxRules;
end
if create
    r=efs.rules(1);
    r.center=x; r.cov=o.covariance*eye(8); r.output=targetVector;
    r.count=1; r.activationEMA=1-o.activationDecay; r.utility=score;
    r.createdAt=efs.episode; r.lastUsed=efs.episode;
    r.successCount=double(detail.accepted); r.baselineCount=double(detail.baselineAvailable);
    efs.rules(end+1)=r;
    info.created=1;
else
    j=a.bestIndex; r=efs.rules(j);
    lr=o.learningRate;
    displacement=x-r.center;
    r.center=r.center+lr*displacement;
    r.cov=(1-lr)*r.cov+lr*(displacement'*displacement)+o.covarianceFloor*lr*eye(8);
    r.cov=(r.cov+r.cov')/2;
    % The target is the actually used parameter vector, corrected toward
    % safety after a failed attempt; it is not merely the model's own output.
    r.output=(1-lr)*r.output+lr*targetVector;
    r.output=min(max(r.output,pm.lower),pm.upper);
    r.utility=(1-o.utilityRate)*r.utility+o.utilityRate*score;
    r.count=r.count+1; r.lastUsed=efs.episode;
    r.successCount=r.successCount+double(detail.accepted);
    r.baselineCount=r.baselineCount+double(detail.baselineAvailable);
    efs.rules(j)=r;
end
% Merge geometrically overlapping rules only if their parameter outputs agree.
% Utility uses max during a merge so a useful rare rule is not washed out.
i=1;
while i<numel(efs.rules)
    j=i+1;
    while j<=numel(efs.rules)
        ri=efs.rules(i); rj=efs.rules(j);
        centerDistance=norm(ri.center-rj.center);
        outputDistance=norm((ri.output-rj.output)./max(pm.upper-pm.lower,eps))/3;
        if centerDistance<o.mergeDistance && outputDistance<o.mergeOutputDistance
            ni=ri.count; nj=rj.count; total=ni+nj;
            center=(ni*ri.center+nj*rj.center)/total;
            di=ri.center-center; dj=rj.center-center;
            ri.cov=(ni*(ri.cov+di'*di)+nj*(rj.cov+dj'*dj))/total;
            ri.center=center;
            ri.output=(ni*ri.output+nj*rj.output)/total;
            ri.count=total;
            ri.activationEMA=min(1,ri.activationEMA+rj.activationEMA);
            ri.utility=max(ri.utility,rj.utility);
            ri.createdAt=min(ri.createdAt,rj.createdAt);
            ri.lastUsed=max(ri.lastUsed,rj.lastUsed);
            ri.successCount=ri.successCount+rj.successCount;
            ri.baselineCount=ri.baselineCount+rj.baselineCount;
            efs.rules(i)=ri; efs.rules(j)=[];
            info.merged=info.merged+1;
        else
            j=j+1;
        end
    end
    i=i+1;
end
useUtility=strcmp(mode,'dmu');
keep=true(1,numel(efs.rules));
for j=1:numel(efs.rules)
    r=efs.rules(j);
    oldEnough=(efs.episode-r.createdAt)>=o.minPruneAge;
    lowUse=r.activationEMA<o.pruneActivation;
    if useUtility
        usefulRare=r.utility>=o.preserveUtility;
        removable=oldEnough && lowUse && r.utility<o.pruneUtility && ~usefulRare;
    else
        removable=oldEnough && lowUse;
    end
    if removable, keep(j)=false; end
end
if ~any(keep)
    [~,j]=max([efs.rules.activationEMA]); keep(j)=true;
end
info.pruned=sum(~keep); efs.rules=efs.rules(keep);
efs.totalCreated=efs.totalCreated+info.created;
efs.totalMerged=efs.totalMerged+info.merged;
efs.totalPruned=efs.totalPruned+info.pruned;
info.ruleCount=numel(efs.rules);
info.ruleUtilization=mean([efs.rules.activationEMA]>=o.pruneActivation);
info.preservedRare=sum([efs.rules.activationEMA]<o.pruneActivation & [efs.rules.utility]>=o.preserveUtility);
info.score=score;
end

function [U,strength,d] = localFeedback(f,cfg,activation)
accepted=localScalar(f,'safetyAccepted',0)>0 && localScalar(f,'planningSuccess',0)>0;
clearance=localScalar(f,'minClearance',-cfg.safe.clearance);
eta=localScalar(f,'maxCurvatureRate',2*cfg.limits.maxCurvatureRate);
qp=localScalar(f,'qpFeasible',0)>0;
clearanceViolation=max(0,cfg.safe.clearance-clearance)/max(cfg.safe.clearance,0.01);
rateViolation=max(0,eta-cfg.limits.maxCurvatureRate)/max(cfg.limits.maxCurvatureRate,0.01);
strength=min(1,0.2*double(~accepted)+0.35*clearanceViolation+0.3*rateViolation+0.1*double(~qp));
d.baselineAvailable=isfield(f,'baseline') && isstruct(f.baseline) && ...
    all(isfield(f.baseline,{'minClearance','qpFeasible','maxCurvatureRate'})) && ...
    isfinite(f.baseline.minClearance) && isfinite(f.baseline.maxCurvatureRate);
d.deltaClearance=NaN; d.deltaQPFeasible=NaN; d.deltaCurvatureRate=NaN;
if d.baselineAvailable
    b=f.baseline;
    d.deltaClearance=clearance-b.minClearance;
    d.deltaQPFeasible=double(qp)-double(b.qpFeasible);
    d.deltaCurvatureRate=eta-b.maxCurvatureRate;
    dc=min(max(d.deltaClearance/max(cfg.safe.clearance,0.01),-2),2);
    de=min(max(d.deltaCurvatureRate/max(cfg.limits.maxCurvatureRate,0.01),-2),2);
    U=0.1*activation+0.5*dc+0.3*d.deltaQPFeasible-0.3*de;
    if dc<0 || de>0, strength=max(strength,min(0.4,0.1*max(-dc,0)+0.1*max(de,0))); end
else
    % Without a matched baseline this is absolute feasibility feedback only;
    % no improvement claim can be attributed to this update.
    U=0.1*activation+0.2*double(accepted)-0.5*min(clearanceViolation,2)-0.3*min(rateViolation,2);
end
U=U-0.5*double(~accepted)-0.1*double(~qp);
U=min(max(U,-2),2);
d.accepted=accepted; d.clearanceViolation=clearanceViolation;
d.curvatureRateViolation=rateViolation; d.utilityAttributable=d.baselineAvailable;
end

function v=localScalar(s,name,fallback)
v=fallback;
if isfield(s,name) && isscalar(s.(name)) && isfinite(s.(name)), v=double(s.(name)); end
end
