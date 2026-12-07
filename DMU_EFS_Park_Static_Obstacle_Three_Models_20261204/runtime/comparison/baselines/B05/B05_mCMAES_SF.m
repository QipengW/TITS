function result=B05_mCMAES_SF(cfg,scenario)
%B05_MCMAES_SF Gaussian/Cauchy CMA with superiority of feasible solutions.
% Ten variables redistribute curvature over a reverse parking arc. Each
% candidate is integrated with the bicycle model from the target outwards;
% no proposed-model path is used as a reference or initial solution.
t0=tic; rng(CM_Seed(cfg,11));
n=10; lambda=16; mu=6; w=log(mu+0.5)-log(1:mu);w=w/sum(w);
m=zeros(n,1);sigma=0.28; C=eye(n); seed=m;
[bestCost,bestViolation]=evaluate(seed,scenario,cfg);
initialCost=bestCost;initialViolation=bestViolation;
best=seed; generations=0; evaluations=1;
feasibleEvaluations=double(bestViolation<=1e-9);
for gen=1:30
    if toc(t0)>=45,break;end
    [V,D]=eig((C+C')/2+1e-8*eye(n));
    A=V*diag(sqrt(max(diag(D),1e-8)))*V';
    X=zeros(n,lambda); fit=zeros(lambda,1);vio=zeros(lambda,1);
    for j=1:lambda
        if mod(j,2)==0
            z=randn(n,1);
        else
            z=max(-4,min(4,tan(pi*(rand(n,1)-0.5))));
        end
        X(:,j)=max(-1,min(1,m+sigma*A*z));
        [fit(j),vio(j)]=evaluate(X(:,j),scenario,cfg);
        evaluations=evaluations+1;
        feasibleEvaluations=feasibleEvaluations+double(vio(j)<=1e-9);
        if better(fit(j),vio(j),bestCost,bestViolation)
            best=X(:,j);bestCost=fit(j);bestViolation=vio(j);
        end
        if toc(t0)>=45,break;end
    end
    count=j;[~,ord]=sortrows([vio(1:count),fit(1:count)],[1 2]);
    use=ord(1:min(mu,count));ww=w(1:numel(use));ww=ww/sum(ww);
    mnew=X(:,use)*ww';Y=(X(:,use)-m)/max(sigma,1e-8);
    C=0.82*C+0.18*(Y*diag(ww)*Y');
    sigma=max(0.05,min(0.5,sigma*exp(0.08*(mean(vio(use)<=1e-9)-0.25))));
    m=mnew;generations=gen;
end
% Full-resolution certification prevents coarse sampled fitness from
% replacing a safe seed with a collision between optimizer samples.
path=B05_GoalOutManeuver(best,scenario,cfg,0.02);
if isempty(path) || min(CM_ClearanceProfile(path,scenario,cfg))<cfg.safe.minClearance
    path=B05_GoalOutManeuver(seed,scenario,cfg,0.02);
    best=seed;
    bestCost=initialCost;bestViolation=initialViolation;
end
seedPath=B05_GoalOutManeuver(seed,scenario,cfg,0.02);
seedClearance=min(CM_ClearanceProfile(seedPath,scenario,cfg));
seedLength=sum(hypot(diff(seedPath(:,1)),diff(seedPath(:,2))));
extra=struct('bestDecision',best,'bestObjective',bestCost, ...
    'constraintViolation',bestViolation,'generations',generations, ...
    'evaluations',evaluations,'feasibleEvaluations',feasibleEvaluations, ...
    'initialObjective',initialCost,'initialViolation',initialViolation, ...
    'seedClearance',seedClearance,'seedLength',seedLength, ...
    'runtimeBudgetSeconds',45, ...
    'initialization','independent goal-out kinematic arc');
result=CM_FinalizeResult('B05-(1+lambda)-mCMA-ES-SF',path,scenario,cfg,extra,toc(t0));
end

function [J,v]=evaluate(z,scenario,cfg)
path=B05_GoalOutManeuver(z,scenario,cfg,0.16);
if isempty(path),J=1e9;v=1e6;return;end
% The approach is straight in an empty lane. Check the full curved and
% in-slot segment plus its junction, with 0.16 m optimizer samples.
idx=find(path(:,4)<0,1,'first');check=path(max(1,idx-1):end,:);
clr=CM_ClearanceProfile(check,scenario,cfg);
v=max(0,cfg.safe.minClearance-min(clr));
xy=path(:,1:2);len=sum(hypot(diff(xy(:,1)),diff(xy(:,2))));
J=len+0.02*sum(diff(z).^2)+0.01*sum(z.^2) ...
    +0.30/max(min(clr),0.03);
end

function yes=better(J,v,bJ,bv)
yes=(v<bv-1e-9)||(abs(v-bv)<=1e-9&&J<bJ);
end
