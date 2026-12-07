function [x, info] = riskTransport(f, cfg, enabled)
%RISKTRANSPORT Risk polarization followed by temperature-scaled logit transport.
% The untransported comparator still uses the same bounded physical features.
if nargin<3, enabled=true; end
o=dmu.efsOptions(cfg);
assert(isnumeric(f) && numel(f)==8,'dmu:RiskFeatureDimension', ...
    'Risk feature vector must contain exactly eight elements.');
f=reshape(f,1,8); lo=reshape(o.featureMin,1,8); hi=reshape(o.featureMax,1,8);
bad=~isfinite(f);
f(bad)=hi(bad);
reverse=logical(reshape(o.riskReverse,1,8));
f(bad & reverse)=lo(bad & reverse);
f(8)=log1p(max(f(8),0)); lo(8)=log1p(max(lo(8),0)); hi(8)=log1p(max(hi(8),0));
z=min(max((f-lo)./max(hi-lo,eps),0),1);
info.normalized=z; info.nonfiniteReplaced=find(bad); info.enabled=logical(enabled);
if enabled
    z(reverse)=1-z(reverse);
    r=min(max(z,o.logitClip),1-o.logitClip);
    logits=log(r./(1-r));
    x=1./(1+exp(-logits/o.temperature));
else
    x=z;
end
info.polarized=z; info.temperature=o.temperature; info.transported=x;
info.definition='sigmoid(logit(risk-polarized bounded feature)/temperature)';
end
