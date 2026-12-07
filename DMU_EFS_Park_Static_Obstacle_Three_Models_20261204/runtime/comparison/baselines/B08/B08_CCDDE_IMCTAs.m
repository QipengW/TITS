function result=B08_CCDDE_IMCTAs(cfg,scenario)
%B08_CCDDE_IMCTAS Competition/cooperation DE with four constraint modes.
% The ten curvature variables use the same independent, kinematic search
% domain as B05; the optimizers are thus compared on matched path variables.
% No proposed-model trajectory is used for initialization.
t0=tic;rng(CM_Seed(cfg,23));
n=10;NP=28;G=30;F=0.65;CR=0.85;budget=45;
X=max(-1,min(1,0.18*randn(n,NP)));X(:,1)=0;
cta=mod(0:NP-1,4)+1;scoreW=ones(1,4);
succ=zeros(1,4);trial=zeros(1,4);
J=zeros(1,NP);V=zeros(1,NP);evaluations=0;feasibleEvaluations=0;
for j=1:NP
    [J(j),V(j)]=evalUncertain(X(:,j),scenario,cfg);
    evaluations=evaluations+1;
    feasibleEvaluations=feasibleEvaluations+double(V(j)<=1e-9);
end
initialObjective=J(1);initialViolation=V(1);generations=0;
for g=1:G
    if toc(t0)>=budget,break;end
    epsg=0.18*(1-g/G)^2;rho=200*(g/G)^1.5+10;
    for j=1:NP
        if toc(t0)>=budget,break;end
        ids=setdiff(1:NP,j);r=ids(randperm(numel(ids),3));
        % Cooperation: import the best parent from another constraint mode.
        if rand<0.30
            other=setdiff(1:4,cta(j));oc=other(randi(numel(other)));
            cand=find(cta==oc);
            if ~isempty(cand)
                [~,k]=min(J(cand)+1e4*V(cand));r(1)=cand(k);
            end
        end
        mutant=X(:,r(1))+F*(X(:,r(2))-X(:,r(3)));
        cross=rand(n,1)<CR;cross(randi(n))=true;
        u=X(:,j);u(cross)=mutant(cross);u=max(-1,min(1,u));
        if rand<0.15
            kk=randi(NP);u=0.8*u+0.2*X(:,kk);
        end
        [ju,vu]=evalUncertain(u,scenario,cfg);
        evaluations=evaluations+1;
        feasibleEvaluations=feasibleEvaluations+double(vu<=1e-9);
        mode=cta(j);trial(mode)=trial(mode)+1;
        if accept(J(j),V(j),ju,vu,mode,epsg,rho)
            X(:,j)=u;J(j)=ju;V(j)=vu;succ(mode)=succ(mode)+1;
        end
    end
    generations=g;
    if mod(g,5)==0
        rate=(succ+0.5)./(trial+1);
        scoreW=0.7*scoreW+0.3*(rate/mean(rate));
        succ(:)=0;trial(:)=0;
        [~,weak]=sort(J+1e4*V,'descend');prob=scoreW/sum(scoreW);
        for z=1:4,cta(weak(z))=roulette(prob);end
    end
end
% Coarse fitness may rank a path that collides at the publication sampling
% resolution. Screen the entire feasible final population, in objective
% order, before declaring failure; this does not change the DE evolution.
eligible=find(V<=1e-9);[~,ord]=sort(J(eligible));ranked=eligible(ord);
decision=zeros(n,1);path=[];b=NaN;fineCandidatesChecked=0;
for jj=ranked(:)'
    fineCandidatesChecked=fineCandidatesChecked+1;
    candidate=B05_GoalOutManeuver(X(:,jj),scenario,cfg,0.02);
    if isempty(candidate),continue;end
    if min(CM_ClearanceProfile(candidate,scenario,cfg))<cfg.safe.minClearance+0.025
        continue;
    end
    decision=X(:,jj);path=candidate;b=jj;break;
end
if isempty(path)
    seedCandidate=B05_GoalOutManeuver(zeros(n,1),scenario,cfg,0.02);
    if ~isempty(seedCandidate) && ...
            min(CM_ClearanceProfile(seedCandidate,scenario,cfg))>=cfg.safe.minClearance+0.025
        path=seedCandidate;b=1;
    end
end
seedPath=B05_GoalOutManeuver(zeros(n,1),scenario,cfg,0.02);
seedLength=sum(hypot(diff(seedPath(:,1)),diff(seedPath(:,2))));
if isnan(b),finalObjective=NaN;finalViolation=NaN;
else,finalObjective=J(b);finalViolation=V(b);end
extra=struct('bestDecision',decision,'objective',finalObjective, ...
    'violation',finalViolation, ...
    'initialObjective',initialObjective,'initialViolation',initialViolation, ...
    'seedLength',seedLength,'CTA',cta,'resourceWeights',scoreW, ...
    'generations',generations,'evaluations',evaluations, ...
    'feasibleEvaluations',feasibleEvaluations, ...
    'fineCandidatesChecked',fineCandidatesChecked, ...
    'runtimeBudgetSeconds',budget, ...
    'decisionDomain','matched kinematic reverse-entry curvature domain');
result=CM_FinalizeResult('B08-CCDDE-IMCTAs',path,scenario,cfg,extra,toc(t0));
end

function yes=accept(j0,v0,j1,v1,mode,epsv,rho)
switch mode
 case 1 % superiority of feasible
   yes=(v1<=1e-9&&v0>1e-9)||(v1<=1e-9&&v0<=1e-9&&j1<j0) ...
       ||(v1>1e-9&&v0>1e-9&&v1<v0);
 case 2 % epsilon constraint
   f0=v0<=epsv;f1=v1<=epsv;
   yes=(f1&&~f0)||(f1&&f0&&j1<j0)||(~f1&&~f0&&v1<v0);
 case 3 % adaptive penalty
   yes=j1+rho*v1<j0+rho*v0;
 otherwise % stochastic ranking
   if rand<0.45,yes=j1<j0;else,yes=v1<v0;end
end
end

function [J,V]=evalUncertain(x,scenario,cfg)
p=B05_GoalOutManeuver(x,scenario,cfg,0.16);
if isempty(p),J=1e9;V=1e6;return;end
idx=find(p(:,4)<0,1,'first');check=p(max(1,idx-1):end,:);
shifts=[0 0;0.04 0;-0.04 0;0 0.04;0 -0.04];
minclr=zeros(size(shifts,1),1);
for s=1:size(shifts,1)
    shifted=scenario;
    shifted.obstacles(:,[1 3])=scenario.obstacles(:,[1 3])+shifts(s,1);
    shifted.obstacles(:,[2 4])=scenario.obstacles(:,[2 4])+shifts(s,2);
    minclr(s)=min(CM_ClearanceProfile(check,shifted,cfg));
end
vNom=max(0,cfg.safe.minClearance-minclr(1));
bad=mean(minclr<cfg.safe.minClearance);
V=vNom+max(0,bad-0.20);
L=sum(hypot(diff(p(:,1)),diff(p(:,2))));
J=L+0.02*sum(diff(x).^2)+0.01*sum(x.^2) ...
    +0.30/max(minclr(1),0.03);
end

function k=roulette(p)
c=cumsum(p);r=rand;k=find(r<=c,1);
if isempty(k),k=numel(p);end
end
