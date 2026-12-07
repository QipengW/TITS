function s = CM_Seed(cfg,offset)
%CM_SEED Reproducible benchmark seed with an optional method-specific offset.
% Set cfg.benchmark.seed before calling a stochastic baseline. Different
% repeated runs can therefore use independent seeds while remaining fully
% reproducible.
if nargin<2, offset=0; end
base=1;
if isfield(cfg,'benchmark') && isfield(cfg.benchmark,'seed') && ~isempty(cfg.benchmark.seed)
    base=double(cfg.benchmark.seed);
end
s=max(0,round(base+offset));
end
