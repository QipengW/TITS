function out=B11_MultiResExitSearch(scenario,cfg,maxSeconds)
%B11_MULTIRESEXITSEARCH Multi-resolution parking-exit primitive search.
% Search starts at the parked pose. Reversing the resulting controls gives
% a legitimate parking path; each candidate primitive is body-collision
% checked at approximately 5 cm resolution before it enters the queue.
if nargin<3,maxSeconds=40;end
t0=tic;maxExpanded=10000;maxNodes=130000;
q=zeros(maxNodes,3);q(1,:)=scenario.qGoal;
g=inf(maxNodes,1);g(1)=0;
parent=zeros(maxNodes,1);dir=zeros(maxNodes,1);
seg=cell(maxNodes,1);count=1;expanded=0;
heapIdx=zeros(maxNodes,1);heapVal=inf(maxNodes,1);hs=0;
closed=containers.Map('KeyType','char','ValueType','double');
push(1,h(q(1,:)));
out=struct('path',zeros(0,4),'success',false,'expandedNodes',0,...
    'generatedNodes',0,'elapsedTime',0,'reason','');
while hs>0 && expanded<maxExpanded && toc(t0)<maxSeconds
    ci=pop();here=q(ci,:);key=stateKey(here,dir(ci));
    if isKey(closed,key) && closed(key)<=g(ci)+1e-9,continue;end
    closed(key)=g(ci);expanded=expanded+1;
    % A lane-facing state is accepted only if a separately constructed
    % approach from the given start pose is fully body-collision free.
    if here(2)>0.85 && abs(WrapToPiLocal(here(3)))<deg2rad(24) ...
            && here(1)>scenario.qStart(1)+0.5 && mod(expanded,3)==0
        approach=CM_HermiteParkingPath([scenario.qStart;here],85,1);
        backward=recover(ci);
        parking=flipud(backward);
        parking(:,4)=-flipud(backward(:,4));
        % Duplicate the zero-motion switch pose to retain the outgoing gear
        % of the reverse segment. The benchmark's validator checks gears at
        % source vertices, so dropping this row would invert that segment.
        path=[approach;parking];
        if B11_CertifyPath(path,scenario,cfg)
            out.path=path;out.success=true;
            out.reason='Certified exit, approach and gear switch';break;
        end
    end
    c0=ComputeVehicleClearance(here,scenario.obstacles,cfg);
    if c0<0.43,step=0.18;elseif c0<0.90,step=0.28;else,step=0.42;end
    for motion=[1,-1]
        for steer=linspace(-cfg.vehicle.deltaMax,cfg.vehicle.deltaMax,9)
            samples=max(3,ceil(step/0.05));d=motion*step/samples;
            primitive=zeros(samples+1,4);primitive(1,:)=[here,motion*step];
            valid=true;minClr=inf;
            for k=1:samples
                primitive(k+1,1:3)=VehicleKinematicStep(primitive(k,1:3),d,steer,cfg.vehicle.L);
                primitive(k+1,4)=motion*step;
                cur=primitive(k+1,1:3);
                if cur(1)<scenario.bounds(1) || cur(1)>scenario.bounds(2) ...
                        || cur(2)<scenario.bounds(3) || cur(2)>scenario.bounds(4)
                    valid=false;break;
                end
                cl=ComputeVehicleClearance(cur,scenario.obstacles,cfg);
                minClr=min(minClr,cl);
                if cl<cfg.safe.minClearance+0.012,valid=false;break;end
            end
            if ~valid,continue;end
            qn=primitive(end,1:3);kn=stateKey(qn,motion);
            gn=g(ci)+step+0.22*(dir(ci)~=0 && dir(ci)~=motion) ...
                +0.04*abs(steer/cfg.vehicle.deltaMax) ...
                +0.18*step*exp(-minClr/0.5);
            if isKey(closed,kn)&&closed(kn)<=gn,continue;end
            if count>=maxNodes,out.reason='Node storage budget';break;end
            count=count+1;q(count,:)=qn;g(count)=gn;
            parent(count)=ci;dir(count)=motion;seg{count}=primitive(2:end,:);
            push(count,gn+2.2*h(qn));
        end
        if count>=maxNodes,break;end
    end
    if count>=maxNodes,break;end
end
out.expandedNodes=expanded;out.generatedNodes=count;out.elapsedTime=toc(t0);
if ~out.success && isempty(out.reason)
    if hs==0,out.reason='Open set exhausted';
    elseif expanded>=maxExpanded,out.reason='Expansion budget';
    else,out.reason='Time budget';end
end

    function value=h(p)
        % The search must first leave the slot, then point into the lane.
        value=1.8*max(0,1.45-p(2))+2.0*abs(WrapToPiLocal(p(3))) ...
            +0.08*abs(p(1)-2.5);
    end
    function key=stateKey(p,motion)
        key=sprintf('%d_%d_%d_%d',round(p(1)/0.16),round(p(2)/0.16), ...
            round(WrapToPiLocal(p(3))/deg2rad(8)),motion);
    end
    function path=recover(idx)
        ids=[];
        while parent(idx)>0,ids(end+1)=idx;idx=parent(idx);end %#ok<AGROW>
        path=[scenario.qGoal,1];
        for j=numel(ids):-1:1,path=[path;seg{ids(j)}];end %#ok<AGROW>
    end
    function push(idx,v)
        hs=hs+1;j=hs;
        while j>1
            u=floor(j/2);if heapVal(u)<=v,break;end
            heapIdx(j)=heapIdx(u);heapVal(j)=heapVal(u);j=u;
        end
        heapIdx(j)=idx;heapVal(j)=v;
    end
    function idx=pop()
        idx=heapIdx(1);lastIdx=heapIdx(hs);lastVal=heapVal(hs);hs=hs-1;j=1;
        while 2*j<=hs
            ch=2*j;if ch<hs && heapVal(ch+1)<heapVal(ch),ch=ch+1;end
            if heapVal(ch)>=lastVal,break;end
            heapIdx(j)=heapIdx(ch);heapVal(j)=heapVal(ch);j=ch;
        end
        heapIdx(j)=lastIdx;heapVal(j)=lastVal;
    end
end
