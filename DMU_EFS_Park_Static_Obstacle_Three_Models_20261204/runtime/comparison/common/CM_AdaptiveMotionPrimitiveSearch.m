function out = CM_AdaptiveMotionPrimitiveSearch(qStart,qGoal,scenario,cfg,opt)
%CM_ADAPTIVEMOTIONPRIMITIVESEARCH Hybrid-state search with adaptive primitive length.
% Short primitives are used near risk/large deviation; long primitives in open space.
if nargin<5, opt=struct(); end
opt=def(opt,'maxIter',12000,'goalTol',0.7,'headingTol',deg2rad(40),'riskScale',0.9,'stepMin',0.20,'stepMax',0.65);
nodes=struct('q',qStart,'g',0,'parent',0,'D',0,'delta',0); open=1; closed=containers.Map('KeyType','char','ValueType','logical'); goalIdx=0; expanded=0;
steers=linspace(-cfg.vehicle.deltaMax,cfg.vehicle.deltaMax,7);
while ~isempty(open)&&expanded<opt.maxIter
    f=zeros(numel(open),1); for z=1:numel(open), q=nodes(open(z)).q; f(z)=nodes(open(z)).g+1.2*(norm(q(1:2)-qGoal(1:2))+0.4*abs(WrapToPiLocal(q(3)-qGoal(3)))); end
    [~,ib]=min(f); ci=open(ib); open(ib)=[]; q=nodes(ci).q; key=keyof(q,cfg,scenario); if isKey(closed,key),continue;end; closed(key)=true; expanded=expanded+1;
    if norm(q(1:2)-qGoal(1:2))<opt.goalTol&&abs(WrapToPiLocal(q(3)-qGoal(3)))<opt.headingTol, goalIdx=ci; break; end
    clr=ComputeVehicleClearance(q,scenario.obstacles,cfg); risk=exp(-max(clr,0)/opt.riskScale); dev=min(1,norm(q(1:2)-qGoal(1:2))/8);
    step=opt.stepMax-(opt.stepMax-opt.stepMin)*max(risk,0.35*(1-dev));
    for dir=[1 -1]
        for delta=steers
            qn=VehicleKinematicStep(q,dir*step,delta,cfg.vehicle.L);
            if qn(1)<scenario.bounds(1)||qn(1)>scenario.bounds(2)||qn(2)<scenario.bounds(3)||qn(2)>scenario.bounds(4),continue;end
            c=ComputeVehicleClearance(qn,scenario.obstacles,cfg); if c<cfg.safe.minClearance,continue;end
            kk=keyof(qn,cfg,scenario); if isKey(closed,kk),continue;end
            cost=nodes(ci).g+step+0.08*abs(delta/cfg.vehicle.deltaMax)+0.45*double(nodes(ci).D~=0&&sign(nodes(ci).D)~=dir)+1.2*exp(-c/0.7)*step;
            nn.q=qn; nn.g=cost; nn.parent=ci; nn.D=dir*step; nn.delta=delta; nodes(end+1)=nn; open(end+1)=numel(nodes); %#ok<AGROW>
        end
    end
end
if goalIdx>0, path=ReconstructPath(nodes,goalIdx); success=true; else, path=[]; success=false; end
out.path=path; out.success=success; out.expandedNodes=expanded; out.nodes=nodes;
end
function k=keyof(q,cfg,scenario)
ix=round((q(1)-scenario.bounds(1))/0.30);iy=round((q(2)-scenario.bounds(3))/0.30);it=round((WrapToPiLocal(q(3))+pi)/deg2rad(12));k=sprintf('%d_%d_%d',ix,iy,it);
end
function s=def(s,varargin)
for k=1:2:numel(varargin)
    n=varargin{k}; v=varargin{k+1};
    if ~isfield(s,n),s.(n)=v;end
end
end
