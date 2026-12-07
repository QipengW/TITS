function result=B08_RevisedPlanner(cfg,sc)
% CCDDE mechanism adaptation: explicit CRAT/CPEM and sampled uncertainty.
clock=tic;budget=120;if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
rng(CM_Seed(cfg,23));
raw=B05_GoalOutManeuver(zeros(10,1),sc,cfg,.04);seedSearch='Original shared B05/B08 curvature seed';
if abs(WrapToPiLocal(sc.qStart(3)))>1e-8||(~isempty(raw)&&any(CM_ClearanceProfile(raw,sc,cfg)<cfg.safe.minClearance)),raw=[];end
front=[];if isempty(raw),front=RP_Reference(sc,cfg,min(90,.75*budget));raw=front.path;end
frontendTime=toc(clock);optimized=[];evolution=struct();template=struct();
if ~isempty(raw)&&toc(clock)<budget
    template=RP_ControlTemplate(raw,cfg);n=template.dimension;NP=28;
    stream=RandStream('mt19937ar','Seed',CM_Seed(cfg,701));offsets=.02*randn(stream,16,2);
    offsets=max(-.04,min(.04,offsets));offsets(1,:)=0;
    X=.03*randn(n,NP);X(:,1)=0;X=max(-1,min(1,X));
    J=inf(1,NP);V=J;evaluations=0;history=[];weights=ones(1,4);accepted=zeros(1,4);attempts=zeros(1,4);
    muF=.6;muCR=.85;executedGenerations=0;
    for j=1:NP
        [J(j),V(j)]=fitness(X(:,j));evaluations=evaluations+1;
        if toc(clock)>=budget,break;end
    end
    initialObjective=J(1);initialViolation=V(1);
    for generation=1:100
        if toc(clock)>=budget,break;end
        successF=[];successCR=[];resource=zeros(1,4);valid=find(isfinite(J));
        if numel(valid)<4,break;end
        for j=valid
            if toc(clock)>=budget,break;end
            probs=weights/sum(weights);mode=find(rand<=cumsum(probs),1);resource(mode)=resource(mode)+1;attempts(mode)=attempts(mode)+1;
            F=max(.05,min(1,muF+.1*tan(pi*(rand-.5))));CR=max(0,min(1,muCR+.1*randn));
            candidates=setdiff(valid,j);order=candidates(randperm(numel(candidates),3));
            [~,best]=min(V(valid)+1e-3*J(valid));elite=valid(best);
            mutant=X(:,j)+F*(X(:,elite)-X(:,j))+F*(X(:,order(1))-X(:,order(2)));
            if rand<.3,mutant=.8*mutant+.2*X(:,order(3));end % cooperative diffusion
            u=X(:,j);mask=rand(n,1)<CR;mask(randi(n))=true;u(mask)=mutant(mask);u=1-abs(mod(u+1,4)-2);
            u=max(-1,min(1,u));[ju,vu]=fitness(u);evaluations=evaluations+1;
            if better(ju,vu,J(j),V(j),mode,generation)
                X(:,j)=u;J(j)=ju;V(j)=vu;accepted(mode)=accepted(mode)+1;
                successF(end+1)=F;successCR(end+1)=CR; %#ok<AGROW>
            end
        end
        rates=(accepted+.5)./(attempts+1);weights=.7*weights+.3*rates/max(mean(rates),eps);weights=max(.1,weights);
        if ~isempty(successF),muF=.9*muF+.1*sum(successF.^2)/sum(successF);muCR=.9*muCR+.1*mean(successCR);end
        [~,best]=min(V+1e-3*J);history(end+1,:)=[generation,J(best),V(best),weights,resource,muF,muCR]; %#ok<AGROW>
        executedGenerations=generation;
    end
    feasible=find(V<=1e-8);[~,order]=sort(J(feasible));feasible=feasible(order);
    for index=feasible
        candidate=RP_ControlDecode(X(:,index),template,.04);
        if all(CM_ClearanceProfile(candidate,sc,cfg)>=cfg.safe.minClearance),optimized=candidate;break;end
    end
    evolution=struct('history',history,'evaluations',evaluations,'generations',executedGenerations, ...
        'CTAResourceWeights',weights,'accepted',accepted,'attempts',attempts,'uncertaintyOffsets',offsets, ...
        'uncertaintySampling','16 presampled bounded Gaussian obstacle offsets; empirical chance threshold .95', ...
        'initialObjective',initialObjective,'initialViolation',initialViolation,'population',X,'objective',J,'violation',V);
end
selected=raw;if ~isempty(optimized),selected=optimized;end
extra=struct('nativeRawPath',raw,'nativeOptimizedPath',optimized,'template',template,'front',front, ...
    'frontendTime',frontendTime,'backendTime',toc(clock)-frontendTime, ...
    'seedSearch',seedSearch,'evolution',evolution,'runtimeBudgetSeconds',budget, ...
    'reproductionStatus','CCDDE/CTA mechanism adaptation; whole-path shooting, not exact paper DCPSP/time-scaling formulation');
result=CM_FinalizeResult('B08-CCDDE sampled chance adaptation',selected,sc,cfg,extra,toc(clock));
    function [cost,violation]=fitness(z),[cost,violation]=RP_ControlFitness(z,template,sc,cfg,offsets,'chance');end
end
function yes=better(J,V,bJ,bV,mode,generation)
switch mode
    case 1,yes=(V<=1e-8&&bV>1e-8)||(V<=1e-8&&bV<=1e-8&&J<bJ)||(V>1e-8&&bV>1e-8&&V<bV);
    case 2,e=.1*max(0,1-generation/100)^2;yes=(V<=e&&bV<=e&&J<bJ)||(V<bV&&~(V<=e&&bV<=e));
    case 3,penalty=10+1000*(generation/100)^2;yes=J+penalty*V<bJ+penalty*bV;
    otherwise,if (V<=1e-8&&bV<=1e-8)||rand<.45,yes=J<bJ;else,yes=V<bV;end
end
end
