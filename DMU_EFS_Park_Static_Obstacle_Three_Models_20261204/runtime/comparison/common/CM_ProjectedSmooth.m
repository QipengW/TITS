function out = CM_ProjectedSmooth(path,scenario,cfg,opt)
%CM_PROJECTEDSMOOTH Toolbox-free corridor/repulsive smoother.
% opt fields: iterations, lambda, refWeight, margin, maxMove, corridorScale.
if nargin<4, opt=struct(); end
opt=defaults(opt,'iterations',80,'lambda',0.35,'refWeight',0.08,'margin',cfg.safe.minClearance,'maxMove',0.08,'corridorScale',0.75);
p=CM_ResamplePath(path,max(40,size(path,1))); ref=p;
for it=1:opt.iterations
    old=p;
    for i=2:size(p,1)-1
        smooth=0.5*(p(i-1,1:2)+p(i+1,1:2))-p(i,1:2);
        refpull=ref(i,1:2)-p(i,1:2);
        dxy=opt.lambda*smooth+opt.refWeight*refpull;
        nd=norm(dxy); if nd>opt.maxMove, dxy=dxy/nd*opt.maxMove; end
        cand=p(i,1:2)+dxy;
        q=[cand p(i,3)];
        if ComputeVehicleClearance(q,scenario.obstacles,cfg)>=opt.margin
            p(i,1:2)=cand;
        end
    end
    hh=CM_PathHeading(p(:,1:2),sign(ref(:,4))); p(:,3)=hh(:,3);
    if max(vecnorm(p(:,1:2)-old(:,1:2),2,2))<1e-4, break; end
end
% preserve endpoints exactly
p(1,1:3)=path(1,1:3); p(end,1:3)=path(end,1:3);
hh=CM_PathHeading(p(:,1:2),sign(ref(:,4))); p(:,3)=hh(:,3);
p4=CM_EnsurePath4(p,1); p=p4(:,1:4);
out=p;
% restore direction from nearest reference arclength
rr=CM_ResamplePath(path,size(out,1)); out(:,4)=sign(rr(:,4)).*max(abs(out(:,4)),1e-4);
end
function v=defaults(v,varargin)
for k=1:2:numel(varargin), if ~isfield(v,varargin{k}), v.(varargin{k})=varargin{k+1}; end, end
end
function th=localHeading(xy,oldth)
dx=[diff(xy(:,1));xy(end,1)-xy(end-1,1)]; dy=[diff(xy(:,2));xy(end,2)-xy(end-1,2)];
th=atan2(dy,dx); if nargin>1 && numel(oldth)==numel(th), th=unwrap(th); end
end
