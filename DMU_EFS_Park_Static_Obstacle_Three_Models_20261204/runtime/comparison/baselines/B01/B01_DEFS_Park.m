function [result,state]=B01_DEFS_Park(cfg,scenario,state)
%B01_DEFS_PARK Adapted DEFS (TFS 2024) used as the adaptive-parameter baseline.
% Paper mechanism retained: enhanced novelty/potential + local prediction
% error for rule creation, adaptive rule merging, quality=utility/sqrt(MSE),
% and forgetting-factor weighted RLS consequents. The regression output is
% adapted to the nine parking-planner parameters used by the proposed model.
if nargin<3,state=[];end; t0=tic;
pso=PSO_ReverseParkingInference(cfg,scenario);
hyb=RiskAwareHybridAStar(cfg,scenario,scenario.qStart,pso.bridgePose);
raw=SpatialErrorGradientBuffer(hyb.path,pso.terminalPath,cfg);
f=ExtractParkingRiskFeatures(raw,pso,hyb,scenario,cfg);x=NormalizeRiskFeatures(f,cfg);
if isempty(state),state=initState(x,cfg);end
[params,state,pred]=predictDEFS(state,x,cfg);
[opt,qp]=TrajectorySmoothing_DynamicCorridorQP(raw,params,scenario,cfg);
[final,curv]=CurvatureRateLimiter(opt,params,cfg); traj=JerkLimitedVelocityProfile(final,params,cfg);
met=ComputePathMetrics(final,scenario,cfg); target=feedbackTarget(params,met,qp,cfg);
state=updateDEFS(state,x,target,pred,cfg);
extra=struct('pso',pso,'hybrid',hyb,'rawPath',raw,'params',params,'qp',qp,'curvatureInfo',curv,'trajectory',traj,'features',f,'ruleCount',numel(state.rules));
result=CM_FinalizeResult('B01-DEFS-Park (adapted)',final,scenario,cfg,extra,toc(t0));
result.success=result.success&&hyb.success&&pso.success;
end
function s=initState(x,cfg)
M=numel(x);P=numel(cfg.param.default);r.c=x(:)';r.S=0.10*eye(M);r.A=zeros(P,M+1);r.A(:,1)=cfg.param.default(:);r.P=cell(P,1);for j=1:P,r.P{j}=100*eye(M+1);end;r.utility=1;r.mse=1e-3;r.age=1;r.count=1;s.rules=r;s.t=1;s.zeta=0.95;s.mergeEvery=5;s.rhoMin=0.70;s.rhoMax=0.90;
end
function [y,s,pred]=predictDEFS(s,x,cfg)
R=numel(s.rules);mu=zeros(R,1);yl=zeros(R,numel(cfg.param.default));z=[1;x(:)];
for i=1:R,d=x(:)'-s.rules(i).c;S=s.rules(i).S+1e-5*eye(numel(x));mu(i)=exp(-0.5*d/S*d');yl(i,:)=(s.rules(i).A*z)';end
w=mu/max(sum(mu),eps);if sum(mu)<eps,w=ones(R,1)/R;end;y=w'*yl;y=max(cfg.param.min,min(cfg.param.max,y));pred.local=yl;pred.mu=mu;pred.w=w;pred.y=y;s.t=s.t+1;
end
function t=feedbackTarget(p,m,qp,cfg)
t=p; risk=max(0,cfg.safe.minClearance-m.minClearance); rough=max(0,m.maxCurvatureRate-p(6));
t(2)=p(2)*(1+0.30*risk);t(3)=p(3)*(1+0.45*rough+0.15*risk);t(4)=p(4)*(1+0.55*rough);t(5)=p(5)+0.08*risk;t(6)=p(6)*(1-0.25*min(1,rough));t(7)=min(p(7),1/cfg.vehicle.Rmin);t(8)=p(8)*(1-0.35*min(1,risk+rough));
if qp.feasible&&m.minClearance>2.5*cfg.safe.minClearance&&m.maxCurvatureRate<0.5*p(6),t(2:4)=0.97*t(2:4);t(8)=1.03*t(8);end
t=max(cfg.param.min,min(cfg.param.max,t));
end
function s=updateDEFS(s,x,target,pred,cfg)
R=numel(s.rules);errs=zeros(R,1);for i=1:R,errs(i)=mean((pred.local(i,:)-target).^2);end
% Enhanced potential proxy: high when far from existing centers but locally coherent.
d2=zeros(R,1);for i=1:R,d2(i)=sum((x-s.rules(i).c).^2);end;nov=min(d2);pot=1-exp(-nov/max(0.05,mean(d2)+eps));errThr=median(errs)+0.5*std(errs);
if pot>0.30 && min(errs)>max(errThr,1e-4) && R<14
    nr=initState(x,cfg);nr=nr.rules;nr.A(:,1)=target(:);s.rules(end+1)=nr;R=R+1;
end
z=[1;x(:)];
for i=1:R
    if i<=numel(pred.mu),lam=pred.mu(i)/max(sum(pred.mu),eps);else,lam=0.2;end
    rr=s.rules(i);rr.age=rr.age+1;rr.count=rr.count+1;alpha=min(0.12,1/rr.count);rr.c=(1-alpha)*rr.c+alpha*x;
    d=x-rr.c;rr.S=(1-alpha)*rr.S+alpha*(d'*d+0.01*eye(numel(x)));rr.utility=rr.utility+(lam-rr.utility)/max(rr.age,1);e=mean((target-(rr.A*z)').^2);rr.mse=0.95*rr.mse+0.05*e;
    for j=1:numel(target),P=rr.P{j};K=(lam*P*z)/(s.zeta+lam*z'*P*z);rr.A(j,:)=rr.A(j,:)+(K*(target(j)-rr.A(j,:)*z))';rr.P{j}=(P-K*z'*P)/s.zeta;end
    s.rules(i)=rr;
end
% Adaptive merge threshold decreases as rule base grows.
if mod(s.t,s.mergeEvery)==0&&numel(s.rules)>1
    rho=s.rhoMax-(s.rhoMax-s.rhoMin)*min(1,(numel(s.rules)-1)/10);i=1;
    while i<=numel(s.rules),j=i+1;while j<=numel(s.rules),d=norm(s.rules(i).c-s.rules(j).c);sim=exp(-d^2/0.2);if sim>rho,s.rules(i)=mergeRules(s.rules(i),s.rules(j));s.rules(j)=[];else,j=j+1;end,end;i=i+1;end
end
% Quality pruning.
if numel(s.rules)>1
 q=arrayfun(@(r)r.utility/sqrt(max(r.mse,1e-6)),s.rules);keep=q>0.05;if ~any(keep),[~,k]=max(q);keep(k)=true;end;s.rules=s.rules(keep);
end
end
function r=mergeRules(a,b)
wa=max(a.count,1);wb=max(b.count,1);r=a;r.c=(wa*a.c+wb*b.c)/(wa+wb);r.S=(wa*a.S+wb*b.S)/(wa+wb);r.A=(wa*a.A+wb*b.A)/(wa+wb);r.count=wa+wb;r.age=max(a.age,b.age);r.utility=(wa*a.utility+wb*b.utility)/(wa+wb);r.mse=(wa*a.mse+wb*b.mse)/(wa+wb);for j=1:numel(r.P),r.P{j}=0.5*(a.P{j}+b.P{j});end
end
