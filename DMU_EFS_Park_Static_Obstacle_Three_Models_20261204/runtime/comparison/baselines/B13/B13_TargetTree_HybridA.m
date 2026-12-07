function result=B13_TargetTree_HybridA(cfg,scenario)
%B13_TARGETTREE_HYBRIDA Deterministic target-tree and Hybrid A* connection.
% Each tree branch is generated from the goal by a kinematic exit maneuver
% (the reverse-time counterpart of parking). Hybrid A* connects the start
% to safe branch roots; the shortest certified complete candidate is kept.
% This local adaptation does not implement every operator of the cited work.
t0=tic; best=zeros(0,4); bestScore=inf;
Rs=cfg.vehicle.Rmin+[0.005 0.04 0.08 0.14 0.22 0.32];
tree=cell(0,1);records=struct('radius',{},'branchSafe',{},'hybridSuccess',{}, ...
    'candidateSafe',{},'expanded',{},'score',{});
for k=1:numel(Rs)
    branch=B13_GoalOutBranch(Rs(k),scenario,cfg,0.04);
    safe=~isempty(branch) && all(CM_ClearanceProfile(branch,scenario,cfg)>=cfg.safe.minClearance+0.002);
    if safe,tree{end+1}=branch;end %#ok<AGROW>
    rec=struct('radius',Rs(k),'branchSafe',safe,'hybridSuccess',false, ...
        'candidateSafe',false,'expanded',0,'score',inf);
    if safe
        bridge=branch(1,1:3);
        c=cfg;c.hybrid.step=(bridge(1)-scenario.qStart(1))/round((bridge(1)-scenario.qStart(1))/0.25);
        c.hybrid.xyResolution=0.20;c.hybrid.thetaResolution=0.10;
        c.hybrid.goalTol=0.11;c.hybrid.headingTol=0.08;
        c.hybrid.maxIter=5000;c.hybrid.wRisk=0.6;c.hybrid.wHeur=1.1;
        h=RiskAwareHybridAStar(c,scenario,scenario.qStart,bridge);
        rec.hybridSuccess=h.success;rec.expanded=h.expandedNodes;
        if h.success && ~isempty(h.path)
            approach=h.path;
            if norm(approach(end,1:2)-bridge(1:2))<0.12 && ...
                    abs(WrapToPiLocal(approach(end,3)-bridge(3)))<0.08
                candidate=[approach;branch];
                candidateSafe=B13_CertifyCandidate(candidate,scenario,cfg);
                rec.candidateSafe=candidateSafe;
                if candidateSafe
                    m=ComputePathMetrics(candidate,scenario,cfg);
                    score=m.pathLength+0.5*m.gearSwitches;
                    rec.score=score;
                    if score<bestScore,best=candidate;bestScore=score;end
                end
            end
        end
    end
    records(end+1)=rec; %#ok<AGROW>
end
extra=struct('targetTreeBranches',{tree},'candidates',records, ...
    'selectedScore',bestScore,'searchMechanism','goal-out target tree + Hybrid A*');
result=CM_FinalizeResult('B13-Target-Tree Hybrid A*',best,scenario,cfg,extra,toc(t0));
result.success=result.success && ~isempty(best);
end
