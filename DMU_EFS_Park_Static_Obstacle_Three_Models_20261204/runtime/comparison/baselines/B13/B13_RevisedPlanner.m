function result=B13_RevisedPlanner(cfg,sc)
clock=tic;budget=120;if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
originalCandidate=B13_TargetTree_HybridA(cfg,sc);
% The goal/root is a legitimate target-tree node, including the zero-stage
% connection. Omitting it needlessly excludes valid Hybrid A* connections.
tree={[sc.qGoal,1]};depth=0;work=0;
for length=[3.2,4,4.8,5.2]
    p=B13_CubicManeuver(sc.qGoal,1,length,0,cfg);
    if all(CM_ClearanceProfile(p,sc,cfg)>=cfg.safe.minClearance),tree{end+1}=p;depth(end+1)=0;end %#ok<AGROW>
end
index=1;
while index<=numel(tree)&&numel(tree)<200&&toc(clock)<budget*.25
    p=tree{index};d=depth(index);index=index+1;if d>=3,continue;end
    for gear=[1,-1]
        for curvature=[-.28,-.14,0,.14,.28]
            chunk=B13_CubicManeuver(p(end,1:3),gear,1.2,curvature,cfg);work=work+size(chunk,1);
            if any(CM_ClearanceProfile(chunk,sc,cfg)<cfg.safe.minClearance),continue;end
            candidate=p;candidate(end,4)=gear;candidate=[candidate;chunk(2:end,:)];
            tree{end+1}=candidate;depth(end+1)=d+1; %#ok<AGROW>
            if numel(tree)>=200,break;end
        end
        if numel(tree)>=200,break;end
    end
end
scores=inf(1,numel(tree));
for j=1:numel(tree),p=tree{j};scores(j)=norm(p(end,1:2)-sc.qStart(1:2))+.5*abs(WrapToPiLocal(p(end,3)-sc.qStart(3)));end
[~,order]=sort(scores);order=unique([1,order],'stable');records={};best=[];bestCost=inf;bestRaw=[];selectedEnhanced=false;selectedTargetIndex=NaN;
if ~isempty(originalCandidate.finalPath)
    best=originalCandidate.finalPath;bestRaw=best;bestCost=estimateTime(best,cfg);
end
for j=order(1:min(12,numel(order)))
    if toc(clock)>=budget,break;end
    outward=tree{j};target=outward(end,1:3);connectionScenario=sc;connectionScenario.qGoal=target;
    front=RP_Reference(connectionScenario,cfg,min(7,max(.1,budget-toc(clock))));
    if ~front.success,records{end+1}=front;continue;end %#ok<AGROW>
    candidate=front.path;
    if size(outward,1)>1
        tail=flipud(outward);dxy=diff(tail(:,1:2));g=sign(sum(dxy.*[cos(tail(1:end-1,3)),sin(tail(1:end-1,3))],2));g(g==0)=1;tail(:,4)=[g;g(end)];
        candidate(end,4)=tail(1,4);candidate=[candidate;tail(2:end,:)];
    end
    if any(CM_ClearanceProfile(candidate,sc,cfg)<cfg.safe.minClearance),continue;end
    time=estimateTime(candidate,cfg);
    records{end+1}=struct('treeIndex',j,'estimatedManeuverTime',time,'front',front); %#ok<AGROW>
    if time<bestCost,best=candidate;bestCost=time;bestRaw=candidate;selectedEnhanced=true;selectedTargetIndex=j;end
end
fallback=[];
if isempty(best)&&toc(clock)<budget
    [best,fallback]=B03_CreateReference(cfg.vehicle.Rmin+.005,cfg,sc);bestRaw=best;
end
optimized=[];if selectedEnhanced,optimized=best;end
extra=struct('nativeRawPath',bestRaw,'nativeOptimizedPath',optimized,'targetTree',{tree},'depth',depth, ...
    'originalCandidate',originalCandidate,'selectedEnhanced',selectedEnhanced,'selectedTargetIndex',selectedTargetIndex, ...
    'candidateRecords',{records},'collisionPoseQueries',work,'estimatedManeuverTime',bestCost,'fallback',fallback, ...
    'runtimeBudgetSeconds',budget,'reproductionStatus', ...
    'Enhanced multi-gear target tree with cubic-parabola transitions; approximate maneuver-time selection; front/back join optimization remains incomplete');
result=CM_FinalizeResult('B13-enhanced cubic target-tree (adapted)',best,sc,cfg,extra,toc(clock));
end
function T=estimateTime(p,cfg)
ds=hypot(diff(p(:,1)),diff(p(:,2)));dtheta=WrapToPiLocal(diff(p(:,3)));g=sign(p(1:end-1,4));g(g==0)=1;
active=ds>1e-9;ds=ds(active);g=g(active);k=2*sin(dtheta(active)/2)./(g.*ds);
delta=atan(cfg.vehicle.L*k);jump=abs(diff(k));
stopped=jump>.8*ds(2:end)+1e-5;steeringDwell=sum(abs(diff(delta)).*stopped)/.6;
T=sum(ds)/.7+2*sum(diff(g)~=0)+steeringDwell;
end
