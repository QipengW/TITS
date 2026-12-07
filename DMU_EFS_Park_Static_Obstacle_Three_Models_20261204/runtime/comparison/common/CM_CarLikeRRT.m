function out=CM_CarLikeRRT(qStart,qGoal,scenario,cfg,opt)
%CM_CARLIKERRT Kinematic RRT for parking, with goal/entry-biased sampling.
if nargin<5,opt=struct();end
opt=def(opt,'maxIter',12000,'maxSeconds',30,'goalBias',0.22,'step',0.55,'goalTol',0.8,'headingTol',deg2rad(45),'seed',7); rng(opt.seed);
nodes=struct('q',qStart,'parent',0,'D',0); success=false; gi=0; steers=linspace(-cfg.vehicle.deltaMax,cfg.vehicle.deltaMax,9);
searchClock=tic;
for it=1:opt.maxIter
    if toc(searchClock)>=opt.maxSeconds,break;end
    if rand<opt.goalBias, qr=qGoal; else, qr=[scenario.bounds(1)+(scenario.bounds(2)-scenario.bounds(1))*rand,scenario.bounds(3)+(scenario.bounds(4)-scenario.bounds(3))*rand,-pi+2*pi*rand]; end
    d=zeros(numel(nodes),1); for j=1:numel(nodes), dq=nodes(j).q; d(j)=norm(dq(1:2)-qr(1:2))+0.5*abs(WrapToPiLocal(dq(3)-qr(3))); end; [~,ni]=min(d); q=nodes(ni).q;
    best=[]; bestScore=inf;
    for dir=[1 -1]
        for de=steers
            qn=VehicleKinematicStep(q,dir*opt.step,de,cfg.vehicle.L); c=ComputeVehicleClearance(qn,scenario.obstacles,cfg); if c<cfg.safe.minClearance,continue;end
            sc=norm(qn(1:2)-qr(1:2))+0.3*abs(WrapToPiLocal(qn(3)-qr(3)))+0.1*abs(de);
            if sc<bestScore,bestScore=sc;best=[qn dir*opt.step];end
        end
    end
    if isempty(best),continue;end
    nn.q=best(1:3);nn.parent=ni;nn.D=best(4);nodes(end+1)=nn; ci=numel(nodes); %#ok<AGROW>
    if norm(nn.q(1:2)-qGoal(1:2))<opt.goalTol&&abs(WrapToPiLocal(nn.q(3)-qGoal(3)))<opt.headingTol, success=true;gi=ci;break;end
end
if success
    path=zeros(0,4);i=gi;while i>0,path=[nodes(i).q nodes(i).D;path];i=nodes(i).parent;end %#ok<AGROW>
else,path=[];end
out.path=path;out.success=success;out.nodes=nodes;
end
function s=def(s,varargin)
for k=1:2:numel(varargin)
    n=varargin{k}; v=varargin{k+1};
    if ~isfield(s,n),s.(n)=v;end
end
end
