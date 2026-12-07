function out=RP_RRT(sc,cfg,seconds)
% Independent car-like RRT with entry/goal bias and dense motion checking.
clock=tic;maxNodes=20000;q=zeros(maxNodes,3);q(1,:)=sc.qStart;parent=zeros(maxNodes,1);edges=cell(maxNodes,1);n=1;checks=0;connectors=0;path=[];
steers=linspace(-cfg.vehicle.deltaMax,cfg.vehicle.deltaMax,7);iterations=0;
known=containers.Map('KeyType','char','ValueType','logical');known(token(sc.qStart))=true;duplicateRejected=0;
while n<maxNodes&&toc(clock)<seconds
    iterations=iterations+1;u=rand;
    if u<.25,target=sc.qGoal;
    elseif u<.5,target=[6*rand-3,sc.laneWidth*rand,2*pi*rand-pi];
    else,target=[sc.bounds(1)+diff(sc.bounds(1:2))*rand,sc.bounds(3)+diff(sc.bounds(3:4))*rand,2*pi*rand-pi];end
    scores=hypot(q(1:n,1)-target(1),q(1:n,2)-target(2))+.6*abs(WrapToPiLocal(q(1:n,3)-target(3)));
    [~,nearest]=min(scores);pose=q(nearest,:);clearance=ComputeVehicleClearance(pose,sc.obstacles,cfg);
    step=max(.12,min(.55,.18+.5*max(0,clearance-cfg.safe.minClearance)));
    best=[];score=inf;
    for gear=[1,-1]
        for steer=steers
            count=ceil(step/.04);chunk=zeros(count+1,4);chunk(1,:)=[pose,gear];state=pose;
            for j=1:count,state=VehicleKinematicStep(state,gear*step/count,steer,cfg.vehicle.L);chunk(j+1,:)=[state,gear];end
            checks=checks+count;
            if any(CM_ClearanceProfile(chunk,sc,cfg)<cfg.safe.minClearance),continue;end
            b=sc.bounds;if state(1)<b(1)||state(1)>b(2)||state(2)<b(3)||state(2)>b(4),continue;end
            if isKey(known,token(state)),duplicateRejected=duplicateRejected+1;continue;end
            cost=norm(state(1:2)-target(1:2))+.6*abs(WrapToPiLocal(state(3)-target(3)));
            if cost<score,score=cost;best=chunk;end
        end
    end
    if isempty(best),continue;end
    n=n+1;q(n,:)=best(end,1:3);parent(n)=nearest;edges{n}=best;known(token(q(n,:)))=true;
    if mod(n,20)==0
        [tail,work]=RP_RSConnect(q(n,:),sc.qGoal,sc,cfg,8);connectors=connectors+work;
        if ~isempty(tail)
            chain={};j=n;while parent(j)>0,chain=[{edges{j}},chain];j=parent(j);end %#ok<AGROW>
            path=[sc.qStart,best(1,4)];
            for j=1:numel(chain),c=chain{j};path(end,4)=c(1,4);path=[path;c(2:end,:)];end %#ok<AGROW>
            path(end,4)=tail(1,4);path=[path;tail(2:end,:)];break;
        end
    end
end
out=struct('path',path,'success',~isempty(path),'nodes',q(1:n,:),'nodeCount',n,'iterations',iterations, ...
    'collisionPoseQueries',checks,'duplicateRejected',duplicateRejected,'rsCandidates',connectors,'elapsedTime',toc(clock), ...
    'sampling','25% goal, 25% slot-entry region, 50% map; clearance-adaptive step');
    function value=token(p)
        value=sprintf('%d,%d,%d',round(p(1)/.08),round(p(2)/.08),round(WrapToPiLocal(p(3))/deg2rad(3)));
    end
end
