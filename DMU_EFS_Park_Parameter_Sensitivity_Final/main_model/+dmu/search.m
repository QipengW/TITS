function [path,info]=search(qStart,qGoal,sc,cfg,params,exitMode)
%SEARCH Continuous-curvature Hybrid A*, with checked G2 analytic connections.
if nargin<6,exitMode=false;end
tStart=tic;path=[];info=struct('success',false,'expandedNodes',0,'reason','','time',0);
if dmu.clearance(qStart,sc,cfg)<cfg.safe.clearance||(~exitMode&&dmu.clearance(qGoal,sc,cfg)<cfg.safe.clearance)
    info.reason='Start or goal violates body clearance';return;
end
if ~exitMode
    for gear=[1,-1]
        path=dmu.connector(qStart,0,qGoal,0,gear,sc,cfg,params);
        if ~isempty(path),info.success=true;info.time=toc(tStart);return;end
    end
end
maxN=cfg.search.maxNodes;capacity=maxN*20;
poses=zeros(capacity,3);ks=zeros(capacity,1);gears=zeros(capacity,1);cost=inf(capacity,1);
parent=zeros(capacity,1);segments=cell(capacity,1);
poses(1,:)=qStart;cost(1)=0;count=1;
heapNode=zeros(capacity,1);heapCost=inf(capacity,1);heapSize=0;
closed=containers.Map('KeyType','char','ValueType','double');
push(1,heuristic(qStart));
step=cfg.search.step;
searchWeight=cfg.search.heuristicWeight;gearPenalty=cfg.search.gearPenalty;
if exitMode,searchWeight=4.0;gearPenalty=.40;end
targets=params.kappaMax*[-1,-.75,-.5,-.25,0,.25,.5,.75,1];
while heapSize>0 && info.expandedNodes<maxN && toc(tStart)<cfg.search.maxSeconds
    idx=pop();q=poses(idx,:);key=stateKey(q,ks(idx),gears(idx));
    if isKey(closed,key)&&closed(key)<=cost(idx)+1e-9,continue;end
    closed(key)=cost(idx);info.expandedNodes=info.expandedNodes+1;
    if exitMode
        if q(2)>1.0 && abs(dmu.wrap(q(3)))<.65
            for forwardLength=[2,3.5,5]
                qEnd=[q(1)+forwardLength,q(2),0];
                kStart=ks(idx);if gears(idx)==-1,kStart=0;end
                link=dmu.connector(q,kStart,qEnd,0,1,sc,cfg,params);
                if ~isempty(link),path=dmu.join(recover(idx),link);info.success=true;break;end
            end
            if info.success,break;end
        end
    elseif norm(q(1:2)-qGoal(1:2))<cfg.search.analyticDistance && (mod(info.expandedNodes,4)==0||norm(q(1:2)-qGoal(1:2))<1.5)
        for gear=[1,-1]
            link=dmu.connector(q,ks(idx),qGoal,0,gear,sc,cfg,params);
            if ~isempty(link),path=dmu.join(recover(idx),link);info.success=true;break;end
        end
        if info.success,break;end
    end
    for gear=[1,-1]
        for desired=targets
            kStart=ks(idx);
            if gears(idx)~=0&&gear~=gears(idx),kStart=desired;end
            kNew=kStart+max(-params.etaMax*step,min(params.etaMax*step,desired-kStart));
            primitive=dmu.rollout(q,kStart,kNew,step,gear,cfg.search.sampleStep);
            qNew=primitive(end,1:3);
            if qNew(1)<sc.bounds(1)||qNew(1)>sc.bounds(2)||qNew(2)<sc.bounds(3)||qNew(2)>sc.bounds(4),continue;end
            clr=inf;valid=true;
            for sample=2:size(primitive,1)
                cl=dmu.clearance(primitive(sample,1:3),sc,cfg);clr=min(clr,cl);
                if cl<cfg.safe.clearance+.008,valid=false;break;end
            end
            if ~valid,continue;end
            gc=cost(idx)+step*(1+(gear<0)*(cfg.search.reversePenalty-1))+...
                gearPenalty*(gears(idx)~=0&&gears(idx)~=gear)+...
                .05*abs(kNew-ks(idx))+params.wRisk*exp(-clr/.5)*step;
            kn=stateKey(qNew,kNew,gear);
            if isKey(closed,kn)&&closed(kn)<=gc,continue;end
            count=count+1;
            if count>capacity,info.reason='Node storage limit';break;end
            poses(count,:)=qNew;ks(count)=kNew;gears(count)=gear;cost(count)=gc;
            parent(count)=idx;segments{count}=primitive;
            push(count,gc+searchWeight*heuristic(qNew));
        end
        if count>capacity,break;end
    end
    if count>capacity,break;end
end
info.time=toc(tStart);info.generatedNodes=min(count,capacity);info.openRemaining=heapSize;
info.minHeadingToLane=min(abs(dmu.wrap(poses(1:min(count,capacity),3))));
info.maxRearAxleY=max(poses(1:min(count,capacity),2));
if ~info.success&&isempty(info.reason)
    if heapSize==0,info.reason='Open set exhausted';
    elseif info.expandedNodes>=maxN,info.reason='Expansion budget exhausted';
    else,info.reason='Time budget exhausted';end
end
    function h=heuristic(q)
        if exitMode
            h=max(0,1.8-q(2))+2.5*abs(dmu.wrap(q(3)))+.08*abs(q(1)-3);
        else
            h=norm(q(1:2)-qGoal(1:2))+1.5*abs(dmu.wrap(q(3)-qGoal(3)));
        end
    end
    function key=stateKey(q,k,g)
        key=sprintf('%d,%d,%d,%d,%d',round(q(1)/cfg.search.xyResolution),round(q(2)/cfg.search.xyResolution),...
            round(dmu.wrap(q(3))/cfg.search.thetaResolution),round(k/(params.kappaMax/4)),g);
    end
    function p=recover(i)
        ids=[];
        while parent(i)>0,ids(end+1)=i;i=parent(i);end %#ok<AGROW>
        p=[];
        for j=numel(ids):-1:1,p=dmu.join(p,segments{ids(j)});end
        if isempty(p),p=[qStart,1,0];end
    end
    function push(i,f)
        heapSize=heapSize+1;j=heapSize;
        while j>1
            up=floor(j/2);if heapCost(up)<=f,break;end
            heapNode(j)=heapNode(up);heapCost(j)=heapCost(up);j=up;
        end
        heapNode(j)=i;heapCost(j)=f;
    end
    function i=pop()
        i=heapNode(1);last=heapNode(heapSize);f=heapCost(heapSize);heapSize=heapSize-1;j=1;
        while 2*j<=heapSize
            child=2*j;if child<heapSize&&heapCost(child+1)<heapCost(child),child=child+1;end
            if heapCost(child)>=f,break;end
            heapNode(j)=heapNode(child);heapCost(j)=heapCost(child);j=child;
        end
        heapNode(j)=last;heapCost(j)=f;
    end
end
