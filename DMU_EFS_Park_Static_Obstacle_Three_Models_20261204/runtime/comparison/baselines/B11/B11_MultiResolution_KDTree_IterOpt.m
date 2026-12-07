function result=B11_MultiResolution_KDTree_IterOpt(cfg,scenario)
%B11_MULTIRESOLUTION_KDTREE_ITEROPT Local paper-derived implementation.
% A multi-resolution primitive search grows from the parked pose to the
% lane; execution reverses that verified motion. Obstacle-neighbor-indexed
% iterative smoothing is accepted only when it preserves body clearance.
t0=tic;
s=B11_MultiResExitSearch(scenario,cfg,38);
p=s.path;
activeCount=[];useKD=false;acceptedRounds=0;
initialObjective=NaN;finalObjective=NaN;
if ~isempty(p)
    mid=[(scenario.obstacles(:,1)+scenario.obstacles(:,3))/2, ...
        (scenario.obstacles(:,2)+scenario.obstacles(:,4))/2];
    useKD=exist('KDTreeSearcher','class')==8 || exist('knnsearch','file')==2;
    if useKD,tree=KDTreeSearcher(mid);else,tree=[];end
    activeCount=zeros(size(p,1),1);
    % Keep the raw search path as a feasible incumbent. Refinement uses
    % conservative trust-region moves and never replaces it with an unsafe
    % path merely to improve smoothness.
    incumbent=p;
    [bestObjective,~]=B11_BackendObjective(incumbent,scenario,cfg);
    initialObjective=bestObjective;
    for outer=1:5
        candidate=incumbent;
        for i=3:size(candidate,1)-2
            if sign(candidate(i-1,4))~=sign(candidate(i,4)) || ...
                    sign(candidate(i,4))~=sign(candidate(i+1,4)),continue;end
            if useKD
                ids=knnsearch(tree,candidate(i,1:2),'K',min(3,size(mid,1)));
            else
                [~,ord]=sort(vecnorm(mid-candidate(i,1:2),2,2));
                ids=ord(1:min(3,numel(ord)));
            end
            activeCount(i)=numel(ids);
            move=0.12*(0.5*(candidate(i-1,1:2)+candidate(i+1,1:2))-candidate(i,1:2));
            if norm(move)>0.008,move=0.008*move/norm(move);end
            trial=candidate(i,:);trial(1:2)=trial(1:2)+move;
            if ComputeVehicleClearance(trial(1:3),scenario.obstacles,cfg)>=cfg.safe.minClearance+0.025
                candidate(i,1:2)=trial(1:2);
            end
        end
        headings=CM_PathHeading(candidate(:,1:2),sign(candidate(:,4)));
        candidate(:,3)=headings(:,3);
        candidate(1,1:3)=scenario.qStart;
        candidate(end,1:3)=scenario.qGoal;
        if B11_CertifyPath(candidate,scenario,cfg)
            [trialObjective,~]=B11_BackendObjective(candidate,scenario,cfg);
            if trialObjective<bestObjective-1e-7
                incumbent=candidate;
                bestObjective=trialObjective;
                acceptedRounds=acceptedRounds+1;
            end
        end
    end
    p=incumbent;
    finalObjective=bestObjective;
end
extra=struct('frontEnd',s,'KDTreeUsed',useKD, ...
    'activeObstacleCount',activeCount,'acceptedOptimizationRounds',acceptedRounds, ...
    'initialObjective',initialObjective,'finalObjective',finalObjective);
result=CM_FinalizeResult('B11-Multi-resolution + KD-tree Iterative Optimization', ...
    p,scenario,cfg,extra,toc(t0));
result.success=result.success && s.success;
end
