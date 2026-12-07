function [best,info]=B05_mCMA_Core(fun,x0,lb,ub,opt)
% Gaussian/Cauchy ensemble, evolution paths, rank-one/rank-mu CMA and SF.
% Source: supplied B05 paper, Algorithms 2-3; task decoder is external.
n=numel(x0);x0=x0(:);lb=lb(:);ub=ub(:);clock=tic;
if nargin<5,opt=struct();end
if ~isfield(opt,'seconds'),opt.seconds=30;end
if ~isfield(opt,'generations'),opt.generations=100;end
if ~isfield(opt,'lambda'),opt.lambda=16;end
% Paper Section 3.2 explicitly selects the elitist (1+lambda) variant.
% The earlier multi-parent mean was a different strategy.
if ~isfield(opt,'mu'),opt.mu=1;end
lambda=2*ceil(opt.lambda/2);mu=max(1,min(floor(lambda/2),opt.mu));w=log(mu+.5)-log(1:mu);w=w/sum(w);mueff=1/sum(w.^2);
cc=(4+mueff/n)/(n+4+2*mueff/n);cs=(mueff+2)/(n+mueff+5);
c1=2/((n+1.3)^2+mueff);cmu=min(1-c1,2*(mueff-2+1/mueff)/((n+2)^2+mueff));
ds=1+2*max(0,sqrt((mueff-1)/(n+1))-1)+cs;chi=sqrt(n)*(1-1/(4*n)+1/(21*n*n));
span=max(ub-lb,1e-12);m=(x0-lb)./span;sigma=.03;C=eye(n);pc=zeros(n,1);ps=pc;
best=x0;[bestJ,bestV]=fun(best);initial=[bestJ,bestV];evaluations=1;history=zeros(0,8);accepted=0;
for generation=1:opt.generations
    if toc(clock)>=opt.seconds,break;end
    [B,D]=eig((C+C')/2);eigen=max(diag(D),1e-12);A=B*diag(sqrt(eigen));invC=B*diag(1./sqrt(eigen))*B';
    X=zeros(n,lambda);J=inf(lambda,1);V=J;count=0;
    for j=1:lambda
        if toc(clock)>=opt.seconds,break;end
        if mod(j,2)==1,z=randn(n,1);else,z=tan(pi*(rand(n,1)-.5));end
        proposal=m+sigma*A*z;
        % Reflection retains support without accumulating mass at a bound.
        proposal=1-abs(mod(proposal,2)-1);X(:,j)=proposal;
        [J(j),V(j)]=fun(lb+span.*proposal);evaluations=evaluations+1;count=count+1;
        if superior(J(j),V(j),bestJ,bestV)
            best=lb+span.*proposal;bestJ=J(j);bestV=V(j);accepted=accepted+1;
        end
    end
    if count==0,break;end
    feasible=V(1:count)<=1e-8;ranking=[~feasible,V(1:count),J(1:count)];
    ranking(feasible,2)=0;ranking(~feasible,3)=0; % infeasible comparisons use CV only
    [~,order]=sortrows(ranking,[1,2,3]);use=order(1:min(mu,count));ww=w(1:numel(use));ww=ww/sum(ww);
    old=m;
    if mu==1,m=(best-lb)./span;else,m=X(:,use)*ww';end
    y=(m-old)/sigma;
    ps=(1-cs)*ps+sqrt(cs*(2-cs)*mueff)*invC*y;
    hsig=norm(ps)/sqrt(1-(1-cs)^(2*generation))/chi < 1.4+2/(n+1);
    pc=(1-cc)*pc+hsig*sqrt(cc*(2-cc)*mueff)*y;
    Y=(X(:,use)-old)/sigma;
    % Positive recombination weights are the documented local adaptation;
    % negative active-CMA weights of paper Algorithm 3 are not used here.
    C=(1-c1-cmu)*C+c1*(pc*pc'+(1-hsig)*cc*(2-cc)*C)+cmu*Y*diag(ww)*Y';
    C=(C+C')/2;sigma=max(1e-5,min(1,sigma*exp(cs/ds*(norm(ps)/chi-1))));
    history(end+1,:)=[generation,bestJ,bestV,sigma,norm(pc),norm(ps),min(eig(C)),count]; %#ok<AGROW>
end
info=struct('initialObjective',initial(1),'initialViolation',initial(2),'objective',bestJ,'violation',bestV, ...
    'evaluations',evaluations,'acceptedImprovements',accepted,'history',history,'covariance',C, ...
    'evolutionPathCovariance',pc,'evolutionPathSigma',ps,'elapsedTime',toc(clock),'options',opt, ...
    'parentCount',mu,'rankMuLearningRate',cmu,'selection','elitist (1+lambda) SF for mu=1', ...
    'adaptation','Standard positive-weight learning parameters: rank-mu rate is zero for mu_eff=1; paper negative-weight parameterization not fully specified; task uses whole-path controls');
end
function yes=superior(J,V,bJ,bV)
feasible=V<=1e-8;bestFeasible=bV<=1e-8;
yes=(feasible&&~bestFeasible)||(feasible&&bestFeasible&&J<bJ)||(~feasible&&~bestFeasible&&V<bV);
end
