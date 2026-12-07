function [params, info] = efsPredict(efs, x, cfg, mode)
%EFSPREDICT Controlled comparator modes with normalized utility reweighting.
if nargin<4, mode='dmu'; end
mode=lower(char(mode));
if strcmp(mode,'no_utility'), mode='woututility'; end
assert(any(strcmp(mode,{'fixed','gaussian','density','defs','dmu','woututility'})), ...
    'dmu:EFSMode','Unknown EFS mode.');
info=dmu.efsActivation(efs,x,cfg);
o=dmu.efsOptions(cfg);
[params,meta]=dmu.efsParameterPolicy([],cfg,0);
weights=info.membershipWeights;
switch mode
    case 'fixed'
        weights=zeros(size(weights));
    case 'density'
        weights=info.densityWeights;
    case {'dmu','woututility'}
        weights=info.membershipWeights.*info.localDensity;
        if strcmp(mode,'dmu')
            utilities=[efs.rules.utility];
            weights=weights.*exp(o.utilityWeight*min(max(utilities,-2),2));
        end
        weights=weights/max(sum(weights),realmin);
end
if ~strcmp(mode,'fixed')
    outputs=vertcat(efs.rules.output);
    v=weights*outputs;
    for j=1:numel(meta.names), params.(meta.names{j})=v(j); end
end
strength=0;
if any(strcmp(mode,{'density','dmu','woututility'}))
    strength=0.22*info.novelty;
end
[params,policy]=dmu.efsParameterPolicy(params,cfg,strength);
info.mode=mode; info.weights=weights; info.parameterPolicy=policy;
info.ruleCount=numel(efs.rules);
info.defsIsExactReproduction=false;
if strcmp(mode,'defs'), info.label=efs.defsLabel; else, info.label=efs.label; end
end
