function out=RP_Lattice(sc,cfg,opt)
% Gear-aware Hybrid A* for independent reference-path generation.
% Continuous bicycle primitives, dense body checks, arbitrary gear changes.
if nargin<3,opt=struct();end
if ~isfield(opt,'seconds'),opt.seconds=30;end
if ~isfield(opt,'nodes'),opt.nodes=16000;end
clock=tic;capacity=opt.nodes*10+1;
q=zeros(capacity,3);q(1,:)=sc.qStart;parent=zeros(capacity,1);cost=inf(capacity,1);cost(1)=0;
gear=ones(capacity,1);steer=zeros(capacity,1);edge=cell(capacity,1);
heap=zeros(capacity*3,1);priority=inf(capacity*3,1);hs=0;n=1;expanded=0;checks=0;rsWork=0;
known=containers.Map('KeyType','char','ValueType','double');known(key(sc.qStart,1,0))=0;
rsHeuristic=reedsSheppConnection('MinTurningRadius',cfg.vehicle.Rmin+1e-4);
heuristicCache=containers.Map('KeyType','char','ValueType','double');
push(1,heuristic(sc.qStart));best=[];reason='Search budget exhausted';
delta=linspace(-cfg.vehicle.deltaMax,cfg.vehicle.deltaMax,7);step=.24;
while hs>0&&expanded<opt.nodes&&toc(clock)<opt.seconds
    index=pop();current=q(index,:);expanded=expanded+1;
    if expanded==1||mod(expanded,35)==0
        [tail,w]=RP_RSConnect(current,sc.qGoal,sc,cfg,48);rsWork=rsWork+w;
        if ~isempty(tail)
            chain={};j=index;
            while parent(j)>0,chain=[{edge{j}},chain];j=parent(j);end %#ok<AGROW>
            best=[sc.qStart,tail(1,4)];
            for c=1:numel(chain)
                chunk=chain{c};best(end,4)=chunk(1,4);best=[best;chunk(2:end,:)]; %#ok<AGROW>
            end
            best(end,4)=tail(1,4);best=[best;tail(2:end,:)];
            reason='Dense checked lattice and RS connection';break;
        end
    end
    for g=[1,-1]
        for st=1:numel(delta)
            de=delta(st);count=ceil(step/.04);h=g*step/count;pose=current;chunk=zeros(count+1,4);chunk(1,:)=[pose,g];
            for j=1:count
                dh=h*tan(de)/cfg.vehicle.L;mid=pose(3)+dh/2;
                factor=1;if abs(dh)>1e-10,factor=sin(dh/2)/(dh/2);end
                pose=[pose(1:2)+h*factor*[cos(mid),sin(mid)],WrapToPiLocal(pose(3)+dh)];
                chunk(j+1,:)=[pose,g];
            end
            b=sc.bounds;if pose(1)<b(1)||pose(1)>b(2)||pose(2)<b(3)||pose(2)>b(4),continue;end
            checks=checks+size(chunk,1);
            if any(CM_ClearanceProfile(chunk,sc,cfg)<cfg.safe.minClearance),continue;end
            next=cost(index)+step*(1+.1*(g<0))+.5*(g~=gear(index))+.08*abs(de-steer(index));
            token=key(pose,g,st);if isKey(known,token)&&known(token)<=next,continue;end
            known(token)=next;n=n+1;
            if n>capacity,reason='Node storage exhausted';break;end
            q(n,:)=pose;parent(n)=index;gear(n)=g;steer(n)=de;cost(n)=next;edge{n}=chunk;
            push(n,next+1.1*heuristic(pose));
        end
        if n>capacity,break;end
    end
    if n>capacity,break;end
end
out=struct('path',best,'success',~isempty(best),'expandedNodes',expanded, ...
    'generatedNodes',min(n,capacity),'collisionPoseQueries',checks,'rsCandidates',rsWork, ...
    'elapsedTime',toc(clock),'reason',reason,'options',opt);
    function token=key(p,g,s)
        % Steering is an edge choice, not an extra pose dimension. Native
        % weighted Hybrid A* is approximate; gear remains a state dimension.
        token=sprintf('%d,%d,%d,%d',round(p(1)/.16),round(p(2)/.16),round(WrapToPiLocal(p(3))/deg2rad(5)),g);
    end
    function v=heuristic(p)
        token=sprintf('%.0f,%.0f,%.0f',p(1)/.3,p(2)/.3,p(3)/deg2rad(10));
        if isKey(heuristicCache,token),v=heuristicCache(token);return;end
        [~,dist]=connect(rsHeuristic,p,sc.qGoal);
        v=max(norm(p(1:2)-sc.qGoal(1:2)),min(dist));
        heuristicCache(token)=v;
    end
    function push(index,value)
        hs=hs+1;pos=hs;heap(pos)=index;priority(pos)=value;
        while pos>1
            up=floor(pos/2);if priority(up)<=priority(pos),break;end
            heap([up pos])=heap([pos up]);priority([up pos])=priority([pos up]);pos=up;
        end
    end
    function index=pop()
        index=heap(1);heap(1)=heap(hs);priority(1)=priority(hs);hs=hs-1;pos=1;
        while 2*pos<=hs
            child=2*pos;if child<hs&&priority(child+1)<priority(child),child=child+1;end
            if priority(pos)<=priority(child),break;end
            heap([pos child])=heap([child pos]);priority([pos child])=priority([child pos]);pos=child;
        end
    end
end
