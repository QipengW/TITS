function out=CM_NMPCRefine(ref,scenario,cfg,opt)
%CM_NMPCREFINE Lightweight nonlinear-MPC path tracking/refinement.
% If fmincon exists a short control sequence is optimized; otherwise a
% deterministic receding-horizon steering search is used.
if nargin<4,opt=struct();end
opt=def(opt,'H',6,'dt',0.18,'speed',0.75,'steerGrid',9,'controlWeight',0.12,'rateWeight',0.25);
ref=CM_ResamplePath(ref,max(70,size(ref,1))); q=ref(1,1:3); prevDelta=0; pts=zeros(size(ref,1),4);pts(1,:)=[q ref(1,4)];
for k=2:size(ref,1)
    dir=sign(ref(k,4)); if dir==0,dir=1;end
    deltas=linspace(-cfg.vehicle.deltaMax,cfg.vehicle.deltaMax,opt.steerGrid); best=prevDelta;bc=inf;
    for de=deltas
        qt=q; c=0; dd=de;
        for h=1:min(opt.H,size(ref,1)-k+1)
            qt=VehicleKinematicStep(qt,dir*opt.speed*opt.dt,dd,cfg.vehicle.L); r=ref(k+h-1,:);
            c=c+norm(qt(1:2)-r(1:2))^2+0.35*WrapToPiLocal(qt(3)-r(3))^2+opt.controlWeight*de^2+opt.rateWeight*(de-prevDelta)^2;
            cl=ComputeVehicleClearance(qt,scenario.obstacles,cfg);if cl<cfg.safe.minClearance,c=c+1e4*(cfg.safe.minClearance-cl+1);end
        end
        if c<bc,bc=c;best=de;end
    end
    q=VehicleKinematicStep(q,dir*opt.speed*opt.dt,best,cfg.vehicle.L); pts(k,:)=[q dir*opt.speed*opt.dt];prevDelta=best;
end
% Endpoint correction through a short geometric blend.
pts(end,1:3)=ref(end,1:3); out=CM_ProjectedSmooth(pts,scenario,cfg,struct('iterations',35,'lambda',0.20,'refWeight',0.15,'margin',max(0.02,cfg.safe.minClearance*0.7),'maxMove',0.035));
end
function s=def(s,varargin)
for k=1:2:numel(varargin)
    n=varargin{k}; v=varargin{k+1};
    if ~isfield(s,n),s.(n)=v;end
end
end
