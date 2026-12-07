function result=B07_ImprovedRRT(cfg,scenario)
%B07_IMPROVEDRRT Goal-biased kinematic RRT with checked parking targets.
% Build a small collision-tested reverse-entry target set from the goal,
% then use car-like RRT to connect the start to a reachable target.  Unlike
% the former Hermite connector, every target branch obeys steering limits.
t0=tic; budgets=struct('maxSeconds',30,'maxIter',20000);
radii=[cfg.vehicle.Rmin+0.005,cfg.vehicle.Rmin+0.06,cfg.vehicle.Rmin+0.12, ...
    cfg.vehicle.Rmin+0.25,cfg.vehicle.Rmin+0.40];
terminalCandidates={}; bridgePoses=[]; clearance=[];
for j=1:numel(radii)
    [term,bridge]=terminalArc(scenario,cfg,radii(j),0.02);
    if isempty(term),continue;end
    cl=min(CM_ClearanceProfile(term,scenario,cfg));
    if cl>=cfg.safe.minClearance
        terminalCandidates{end+1}=term; %#ok<AGROW>
        bridgePoses(end+1,:)=bridge; %#ok<AGROW>
        clearance(end+1)=cl; %#ok<AGROW>
    end
end
selected=0;rrt=struct('success',false,'path',[],'nodes',[]);path=[];
trialLog=cell(0,1);
% Visit the nearest safe target first. Each branch gets its own share of
% the total budget, so one difficult target cannot starve the others.
order=1:numel(clearance);
for rank=1:numel(order)
    if toc(t0)>=budgets.maxSeconds,break;end
    i=order(rank);remaining=min(8,max(1,budgets.maxSeconds-toc(t0)));
    target=bridgePoses(i,:);
    trial=CM_CarLikeRRT(scenario.qStart,target,scenario,cfg,struct( ...
        'maxIter',budgets.maxIter,'maxSeconds',remaining, ...
        'goalBias',0.85,'step',0.20,'goalTol',0.09, ...
        'headingTol',deg2rad(3),'seed',CM_Seed(cfg,13+i)));
    rrt=trial;
    if ~trial.success,trialLog{end+1}=sprintf('target %d: RRT timeout',i);continue;end %#ok<AGROW>
    front=trial.path;
    gap=target(1:2)-front(end,1:2);
    yawerr=abs(WrapToPiLocal(front(end,3)-target(3)));
    lateral=abs(dot(gap,[-sin(front(end,3)),cos(front(end,3))]));
    if yawerr>deg2rad(2)||lateral>1e-6
        trialLog{end+1}=sprintf('target %d: yaw %.4f lateral %.4f',i,yawerr,lateral); %#ok<AGROW>
        continue;
    end
    % A short exact straight primitive closes the RRT goal tolerance.
    closing=dot(gap,[cos(front(end,3)),sin(front(end,3))]);
    if abs(closing)>0.12
        trialLog{end+1}=sprintf('target %d: closing %.4f',i,closing); %#ok<AGROW>
        continue;
    end
    front(end,4)=sign(closing);if front(end,4)==0,front(end,4)=1;end
    candidate=[front;terminalCandidates{i}];
    % Remove the one repeated bridge pose only when the gap is exactly zero.
    if norm(gap)<1e-10,candidate=[front(1:end-1,:);terminalCandidates{i}];end
    cmin=min(CM_ClearanceProfile(candidate,scenario,cfg));
    if cmin<cfg.safe.minClearance
        trialLog{end+1}=sprintf('target %d: clearance %.4f',i,cmin); %#ok<AGROW>
        continue;
    end
    path=candidate;rrt=trial;selected=i;break;
end
extra=struct('rrt',rrt,'targetBranches',{terminalCandidates}, ...
    'bridgePoses',bridgePoses,'selectedTarget',selected, ...
    'runtimeBudgetSeconds',budgets.maxSeconds,'trialLog',{trialLog});
result=CM_FinalizeResult('B07-Improved RRT Parking',path,scenario,cfg,extra,toc(t0));
result.success=result.success&&selected>0&&rrt.success;
end

function [term,bridge]=terminalArc(scenario,cfg,R,ds)
% Reverse parking is obtained by reversing a forward exit from the goal.
% The exit uses one straight part and a quarter turn. A trapezoidal
% curvature profile limits spatial curvature rate to 0.7 1/m^2.
peak=1/R;rate=0.7;L=pi/(2*peak)+peak/rate;
for pass=1:2
    narc=max(2,ceil(L/ds));u=((1:narc)'-0.5)/narc;
    envelope=min([ones(narc,1),u/0.064,(1-u)/0.064],[],2);
    kap=peak*envelope;L=(pi/2)/mean(kap);
end
h=L/narc;kap=kap*(pi/2)/sum(kap*h);
q=[0 0 pi/2];arc=zeros(narc+1,3);arc(1,:)=q;
for k=1:narc
    dth=-h*kap(k);mid=q(3)+dth/2;
    q=[q(1:2)+h*[cos(mid),sin(mid)],q(3)+dth];
    arc(k+1,:)=q;
end
straight=scenario.qStart(2)-scenario.qGoal(2)-arc(end,2);
if straight<=0,term=[];bridge=[];return;end
ns=max(1,ceil(straight/ds));q=scenario.qGoal;hs=straight/ns;
out=zeros(ns+narc+1,3);out(1,:)=q;
for k=1:ns
    q=[q(1:2)+hs*[cos(q(3)),sin(q(3))],q(3)];out(k+1,:)=q;
end
for k=2:narc+1
    out(ns+k,1:2)=q(1:2)+arc(k,1:2)-arc(1,1:2);
    out(ns+k,3)=arc(k,3);
end
bridge=out(end,:);
term=[flipud(out),-ones(size(out,1),1)];
term(end,1:3)=scenario.qGoal;
end
