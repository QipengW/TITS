function [terminal,info]=terminal(sc,cfg,params,usePSO)
%TERMINAL Target-rooted feasible seed and five-dimensional maneuver PSO.
% Engineering extension, not a claimed equation-by-equation reproduction of
% an external paper. A particle deforms the actual signed-curvature maneuver,
% not just its endpoint. An unchanged feasible seed is a permanent anchor.
persistent cacheKeys cachePaths
if isempty(cacheKeys), cacheKeys={}; cachePaths={}; end
if nargin<4, usePSO=true; end
timer=tic; terminal=[];
identity=[0 1 1 1 1];
parameterNames={'bridgeExtension','earlyLengthScale','lateLengthScale', ...
    'earlyCurvatureScale','lateCurvatureScale'};
info=struct('success',false,'expandedNodes',0,'cacheHit',false, ...
    'psoEvaluations',0,'strictEvaluations',0,'feasibleEvaluationCount',0, ...
    'feasibleParticleCount',0,'bestCost',inf,'cost',inf,'bridgePose',[], ...
    'reason','','bestParticle',identity,'parameterNames',{parameterNames}, ...
    'extension',0,'minClearance',-inf,'pathLength',inf,'elapsedTime',0, ...
    'identityPreserved',true,'isExactPaperReproduction',false);
info.model='Target-rooted feasible maneuver with five-dimensional continuous PSO deformation';
cacheEnabled=~isfield(cfg.search,'cacheEnabled') || cfg.search.cacheEnabled;
% The deterministic feasible-seed cache does not depend on the random seed.
% Changing physical geometry or geometric search limits invalidates the seed.
keyValues=[sc.qGoal,sc.obstacles(:)',sc.bounds,sc.laneWidth, ...
    cfg.vehicle.front,cfg.vehicle.rear,cfg.vehicle.width,cfg.vehicle.wheelbase, ...
    cfg.safe.clearance,params.kappaMax,params.etaMax,cfg.search.step, ...
    cfg.search.xyResolution,cfg.search.thetaResolution,cfg.search.sampleStep, ...
    cfg.search.heuristicWeight,cfg.search.gearPenalty,cfg.search.maxNodes];
key=sprintf('%.17g,',keyValues);
found=[];
if cacheEnabled, found=find(strcmp(cacheKeys,key),1); end
if ~isempty(found)
    exitPath=cachePaths{found}; info.cacheHit=true;
else
    [exitPath,treeInfo]=dmu.search(sc.qGoal,[4,sc.laneWidth/2,0],sc,cfg,params,true);
    info.expandedNodes=treeInfo.expandedNodes;
    if ~treeInfo.success || isempty(exitPath)
        info.reason=treeInfo.reason; info.elapsedTime=toc(timer); return;
    end
    if cacheEnabled
        cacheKeys{end+1}=key; cachePaths{end+1}=exitPath;
        if numel(cacheKeys)>64, cacheKeys(1)=[]; cachePaths(1)=[]; end
    end
end
if size(exitPath,2)~=5 || any(~isfinite(exitPath(:)))
    info.reason='Target-rooted seed has invalid path data'; info.elapsedTime=toc(timer); return;
end
% A bridge is connected with zero curvature. Preserve a stopped steering
% event when the last moving edge happens to end at nonzero curvature.
if abs(exitPath(end,5))>1e-10
    stopped=exitPath(end,:); stopped(5)=0; exitPath=[exitPath;stopped];
end
seedLength=hypot(diff(exitPath(:,1)),diff(exitPath(:,2)));
progress=[0;cumsum(seedLength)]; progress=progress/max(progress(end),eps);
moving=seedLength>1e-9;
info.seedMovingEdges=sum(moving); info.seedStationaryEvents=sum(~moving);
info.seedPathLength=sum(seedLength);
radius=max(0,params.bridgeRadius);
bounds=[0 radius;.94 1.06;.94 1.06;.94 1.04;.94 1.04];
if isfield(cfg.pso,'maneuverBounds')
    given=cfg.pso.maneuverBounds;
    assert(isequal(size(given),[5 2]) && all(isfinite(given(:))), ...
        'dmu:PSOBounds','maneuverBounds must be a finite 5-by-2 matrix.');
    bounds=given; bounds(1,:)=[max(0,bounds(1,1)),min(radius,bounds(1,2))];
end
assert(all(bounds(:,1)<=identity') && all(bounds(:,2)>=identity'), ...
    'dmu:PSOIdentity','The PSO bounds must contain the identity seed.');
assert(all(bounds(2:end,1)>0),'dmu:PSOScale','Maneuver scale bounds must be positive.');
info.parameterBounds=bounds;
lo=bounds(:,1)'; hi=bounds(:,2)'; span=hi-lo;
coarseStep=.12;
[anchorCost,~,anchorDetail]=evaluate(identity,coarseStep,false);
info.psoEvaluations=1;
info.feasibleEvaluationCount=double(isfinite(anchorCost));
info.identityCost=anchorCost;
if ~isfinite(anchorCost)
    info.reason=['Feasible-seed re-integration failed: ' anchorDetail.reason];
    info.elapsedTime=toc(timer); return;
end
bestParticle=identity; bestCoarseCost=anchorCost;
personal=identity; personalCost=anchorCost;
if usePSO
    n=max(1,round(cfg.pso.numParticles)); iterations=max(1,round(cfg.pso.maxIter));
    X=lo+rand(n,5).*span; X(1,:)=identity;
    % Keep one bridge-only probe, with all remaining particles free in 5-D.
    if n>=2, X(2,:)=identity; X(2,1)=radius/2; end
    V=zeros(n,5); personal=X; personalCost=inf(n,1); personalCost(1)=anchorCost;
    velocityLimit=.25*span;
    info.costHistory=nan(iterations,1);
    for it=1:iterations
        % Particle 1 is a permanent identity anchor; its cached objective is
        % never displaced by random/social updates.
        for j=2:n
            [cost,~,~]=evaluate(X(j,:),coarseStep,false);
            info.psoEvaluations=info.psoEvaluations+1;
            info.feasibleEvaluationCount=info.feasibleEvaluationCount+double(isfinite(cost));
            if cost<personalCost(j), personalCost(j)=cost; personal(j,:)=X(j,:); end
            if cost<bestCoarseCost, bestCoarseCost=cost; bestParticle=X(j,:); end
        end
        info.costHistory(it)=bestCoarseCost;
        V=cfg.pso.inertia*V+cfg.pso.cognitive*rand(n,5).*(personal-X)+ ...
            cfg.pso.social*rand(n,5).*(bestParticle-X);
        V=min(max(V,-velocityLimit),velocityLimit);
        X=min(max(X+V,lo),hi);
        X(1,:)=identity; V(1,:)=0;
    end
else
    info.costHistory=anchorCost;
end
info.feasibleParticleCount=sum(isfinite(personalCost));
info.coarseBestParticle=bestParticle; info.coarseBestCost=bestCoarseCost;
% Coarse-safe particles are proposals. Re-integrate and validate every finite
% personal best, including the unchanged seed, before selecting the result.
[~,order]=sort(personalCost);
bestPath=[]; bestDetail=struct(); bestStrict=inf;
for jj=1:numel(order)
    j=order(jj);
    if ~isfinite(personalCost(j)), continue; end
    [cost,candidate,detail]=evaluate(personal(j,:),cfg.validation.sampleStep,true);
    info.strictEvaluations=info.strictEvaluations+1;
    if cost<bestStrict
        bestStrict=cost; bestPath=candidate; bestParticle=personal(j,:); bestDetail=detail;
    end
end
if isempty(bestPath)
    info.reason='No maneuver particle passed strict swept-pose physical validation';
    info.elapsedTime=toc(timer); return;
end
terminal=dmu.reversePath(bestPath);
info.success=true; info.bestCost=bestStrict; info.cost=bestStrict;
info.bestParticle=bestParticle; info.extension=bestParticle(1);
info.bridgePose=terminal(1,1:3); info.minClearance=bestDetail.minClearance;
info.pathLength=bestDetail.pathLength; info.validation=bestDetail.validation;
info.fitnessComponents=bestDetail.components; info.elapsedTime=toc(timer);

    function [cost,p,detail]=evaluate(particle,step,strict)
        cost=inf; p=[];
        detail=struct('reason','','minClearance',-inf,'pathLength',inf, ...
            'validation',struct(),'components',struct());
        lengthScale=particle(2)+(particle(3)-particle(2))*(progress(1:end-1)+progress(2:end))/2;
        curvatureScale=particle(4)+(particle(5)-particle(4))*progress;
        k=exitPath(:,5).*curvatureScale;
        lengths=seedLength.*lengthScale;
        kLimit=min(params.kappaMax,cfg.limits.maxCurvature);
        etaLimit=min(params.etaMax,cfg.limits.maxCurvatureRate);
        if any(abs(k)>kLimit+1e-9)
            detail.reason='Curvature bound exceeded'; return;
        end
        rate=abs(diff(k));
        if any(rate(moving)./lengths(moving)>etaLimit+1e-8)
            detail.reason='Moving curvature-rate bound exceeded'; return;
        end
        q=sc.qGoal;
        p=[q,exitPath(1,4),k(1)];
        minimum=dmu.clearance(q,sc,cfg);
        if minimum<cfg.safe.clearance-1e-8
            p=[]; detail.reason='Target pose clearance insufficient'; return;
        end
        for edge=1:numel(seedLength)
            gear=exitPath(edge,4); p(end,4)=gear;
            if moving(edge)
                segment=dmu.rollout(q,k(edge),k(edge+1),lengths(edge),gear,step);
                if ~insideBounds(segment(:,1:2))
                    p=[]; detail.reason='Candidate left scenario bounds'; return;
                end
                for pose=2:size(segment,1)
                    c=dmu.clearance(segment(pose,1:3),sc,cfg);
                    minimum=min(minimum,c);
                    if c<cfg.safe.clearance-1e-8
                        p=[]; detail.reason='Candidate body collision or insufficient clearance'; return;
                    end
                end
                p=[p;segment(2:end,:)]; %#ok<AGROW>
                q=segment(end,1:3);
            else
                % Preserve the actual stop: same body pose, potentially a new
                % curvature and gear. No instantaneous heading change.
                p=[p;q,exitPath(edge+1,4),k(edge+1)]; %#ok<AGROW>
            end
        end
        if abs(p(end,5))>1e-9
            p=[]; detail.reason='Bridge curvature must be zero'; return;
        end
        if particle(1)>1e-9
            extra=dmu.rollout(q,0,0,particle(1),1,step);
            if ~insideBounds(extra(:,1:2))
                p=[]; detail.reason='Bridge extension left scenario bounds'; return;
            end
            for pose=2:size(extra,1)
                c=dmu.clearance(extra(pose,1:3),sc,cfg); minimum=min(minimum,c);
                if c<cfg.safe.clearance-1e-8
                    p=[]; detail.reason='Bridge extension clearance insufficient'; return;
                end
            end
            p=dmu.join(p,extra);
        end
        if strict
            validationScenario=sc;
            validationScenario.qStart=sc.qGoal;
            validationScenario.qGoal=p(end,1:3);
            [accepted,check]=dmu.validate(p,validationScenario,cfg,params);
            detail.validation=check;
            if ~accepted
                p=[]; detail.reason=strjoin(check.reasons,', '); return;
            end
            minimum=check.metrics.minClearance;
        end
        q=p(end,1:3); pathLength=sum(hypot(diff(p(:,1)),diff(p(:,2))));
        connectionDistance=norm(q(1:2)-sc.qStart(1:2));
        connectionHeading=abs(dmu.wrap(q(3)-sc.qStart(3)));
        risk=params.wRisk*exp(-max(minimum,0)/.5);
        cost=connectionDistance+.35*connectionHeading+.2*pathLength+risk;
        detail.minClearance=minimum; detail.pathLength=pathLength;
        detail.components=struct('connectionDistance',connectionDistance, ...
            'headingPenalty',.35*connectionHeading,'lengthPenalty',.2*pathLength, ...
            'pathMinimumClearanceRisk',risk);
        detail.reason='';
    end

    function yes=insideBounds(xy)
        b=sc.bounds;
        yes=all(xy(:,1)>=b(1)-1e-9 & xy(:,1)<=b(2)+1e-9 & ...
            xy(:,2)>=b(3)-1e-9 & xy(:,2)<=b(4)+1e-9);
    end

end
