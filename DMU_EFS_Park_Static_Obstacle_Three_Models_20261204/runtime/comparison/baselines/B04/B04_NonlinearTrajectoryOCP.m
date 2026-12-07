function [path,info]=B04_NonlinearTrajectoryOCP(reference,scenario,cfg,seconds,policy)
% Genuine nonlinear trajectory OCP, following B04 paper Eq. (8)-(10).
% Local solver adaptation: fmincon interior-point replaces C++ IPOPT.
% This is a full-horizon optimizer, not a claim of receding-horizon control.
if nargin<4,seconds=60;end
if nargin<5,policy=struct('mode','b04');end
path=[];clock=tic;
psro=strcmp(policy.mode,'psro');fractions=(1:7)/8;collisionReserve=1e-4;
initial=B04_CubicInitialTrajectory(reference,cfg,40,fractions);N=numel(initial.time)-1;
qref=initial.pose;sample=initial.arc;referenceAll=initial.referenceAll;timeFractions=initial.timeFractions;
planeRows=zeros(0,4);
if psro,planeRadius=policy.radius+1;else,planeRadius=norm([diff(scenario.bounds(1:2)),diff(scenario.bounds(3:4))]);end
    planes=RP_SupportPlanes(referenceAll,scenario,cfg,planeRadius);
    for poseIndex=1:numel(planes)
        planeRows=[planeRows;repmat(poseIndex,size(planes{poseIndex},1),1),planes{poseIndex}]; %#ok<AGROW>
    end
g=initial.gear;T=initial.duration;dt=T*timeFractions;v=initial.velocity;
Q=[qref,v];U=zeros(N,2);
U(:,1)=atan(cfg.vehicle.L*diff(qref(:,3))./(max(diff(sample),1e-8).*g(1:N)));
U(:,1)=max(-cfg.vehicle.deltaMax,min(cfg.vehicle.deltaMax,U(:,1)));
U(:,2)=diff(v)./dt;
x0=[Q(:);U(:);T];numQ=numel(Q);numU=numel(U);
lb=[repmat([scenario.bounds(1);scenario.bounds(3);-4*pi;-1],N+1,1)]; %#ok<NASGU>
% Q(:) is column-major: x block, y block, theta block, v block.
lb=[repmat(scenario.bounds(1),N+1,1);repmat(scenario.bounds(3),N+1,1);repmat(-4*pi,N+1,1);-ones(N+1,1); ...
    -cfg.vehicle.deltaMax*ones(N,1);-.6*ones(N,1);max(5,sample(end)/1.0)];
ub=[repmat(scenario.bounds(2),N+1,1);repmat(scenario.bounds(4),N+1,1);repmat(4*pi,N+1,1);ones(N+1,1); ...
    cfg.vehicle.deltaMax*ones(N,1);.6*ones(N,1);max(180,T*2)];
if ~psro,lb(end)=T;ub(end)=T;end % B04 paper optimizes assigned time nodes.
if psro
    widths=[policy.radius*ones(2*(N+1),1);policy.angle*ones(N+1,1)];
    lb(1:3*(N+1))=max(lb(1:3*(N+1)),qref(:)-widths);
    ub(1:3*(N+1))=min(ub(1:3*(N+1)),qref(:)+widths);
end
initialObjective=objective(x0);
[initialC,initialEq]=constraints(x0);
feasibleX={};feasibleJ=[];auditObjectiveCalls=0;
if max([0;initialC])<=1e-8&&max(abs(initialEq))<=1e-4,feasibleX={x0};feasibleJ=initialObjective;end
opts=optimoptions('fmincon','Algorithm','interior-point','HessianApproximation','lbfgs','Display','off','MaxIterations',1000, ...
    'MaxFunctionEvaluations',500000,'ConstraintTolerance',1e-8,'OptimalityTolerance',1e-4,'OutputFcn',@stop);
[x,J,exitflag,output]=fmincon(@objective,x0,[],[],[],[],lb,ub,@constraints,opts);
[terminalC,terminalEq]=constraints(x);terminalObjective=J;selectedSource='terminal iterate rejected';
[candidate,rollout]=replay(x);selected=x;
[~,ranking]=sort(feasibleJ);strictCandidatesChecked=0;
for candidateIndex=ranking(:)'
    [proposal,proposalRollout]=replay(feasibleX{candidateIndex});strictCandidatesChecked=strictCandidatesChecked+1;
    if norm(proposal(end,1:2)-scenario.qGoal(1:2))<=.04&&all(CM_ClearanceProfile(proposal,scenario,cfg)>=cfg.safe.minClearance)
        selected=feasibleX{candidateIndex};candidate=proposal;rollout=proposalRollout;J=feasibleJ(candidateIndex);path=candidate;
        selectedSource='best strictly replayed feasible iterate';
        if norm(selected-x0,inf)<1e-9,selectedSource='initial cubic schedule retained; no certified objective improvement';end
        break;
    end
end
[c,eq]=constraints(selected);[Q,U,T]=decode(selected);
endpoint=norm(candidate(end,1:2)-scenario.qGoal(1:2));
info=struct('solver','fmincon interior-point L-BFGS; full-horizon nonlinear OCP','N',N,'state',Q,'control',U, ...
    'policy',policy,'collisionCollocationFractions',fractions,'collisionConstraintReserve',collisionReserve,'initialMaxInequalityViolation',max([0;initialC]),'initialMaxEqualityViolation',max(abs(initialEq)), ...
    'duration',T,'timeFractions',timeFractions,'initialization',initial,'initialObjective',initialObjective,'finalObjective',J,'exitflag',exitflag, ...
    'output',output,'maxInequalityViolation',max([0;c]),'maxEqualityViolation',max(abs(eq)), ...
    'candidate',candidate,'candidateAccepted',~isempty(path),'endpointError',endpoint,'elapsedTime',toc(clock));
info.nativeRollout=rollout;info.nativeRolloutColumns={'t','x','y','theta','v','steer','a'};
info.solverTerminalObjective=terminalObjective;info.solverTerminalMaxInequality=max([0;terminalC]);info.solverTerminalMaxEquality=max(abs(terminalEq));
info.selectedSource=selectedSource;info.feasibleIterateObjectives=feasibleJ;info.feasibleIterates=feasibleX;info.strictCandidatesChecked=strictCandidatesChecked;
info.objectiveAuditCalls=auditObjectiveCalls;info.totalObjectiveEvaluations=output.funcCount+auditObjectiveCalls+1;
info.initialNodeFeasible=max([0;initialC])<=1e-8&&max(abs(initialEq))<=1e-4;
info.objectiveImprovedWithinFeasibleSet=info.initialNodeFeasible&&~isempty(path)&&J<initialObjective-1e-8;
info.restoredFeasibility=~info.initialNodeFeasible&&~isempty(path);
    function [q,u,t]=decode(z)
        q=reshape(z(1:numQ),N+1,4);u=reshape(z(numQ+1:numQ+numU),N,2);t=z(end);
    end
    function value=objective(z)
        [q,u,t]=decode(z);h=t*timeFractions;between=(h(1:end-1)+h(2:end))/2;
        if psro,value=t+.1*sum(u(:,2).^2.*h)+.1*sum(diff(u(:,1)).^2./between);return;end
        % Paper's four terms, in the shared rear-axle coordinate convention.
        value=200*sum(sum(q(:,1:2).^2))+100*sum(u(:).^2) ...
            +100*sum(sum(diff(u).^2))+400*sum(abs(q(1:N,4)).*h);
    end
    function [c,eq]=constraints(z)
        [q,u,t]=decode(z);h=t*timeFractions;curvature=tan(u(:,1))/cfg.vehicle.L;
        D=h.*(q(1:N,4)+q(2:N+1,4))/2;dh=D.*curvature;mid=q(1:N,3)+dh/2;
        scale=ones(N,1);moving=abs(dh)>1e-7;scale(moving)=sin(dh(moving)/2)./(dh(moving)/2);
        pred=[q(1:N,1:2)+(D.*scale).*[cos(mid),sin(mid)],q(1:N,3)+dh,q(1:N,4)+h.*u(:,2)];
        eq=q(2:N+1,:)-pred;
        eq=[eq(:);q(1,:)'-[scenario.qStart,0]';q(end,:)'-[scenario.qGoal,0]'];
        allPoses=q(:,1:3);
        for tau=fractions
            distance=tau*h.*q(1:N,4)+.5*(tau*h).^2.*u(:,2);angle=distance.*curvature;
            scale=ones(N,1);moving=abs(angle)>1e-7;scale(moving)=sin(angle(moving)/2)./(angle(moving)/2);
            middle=q(1:N,3)+angle/2;
            allPoses=[allPoses;q(1:N,1:2)+(distance.*scale).*[cos(middle),sin(middle)],q(1:N,3)+angle]; %#ok<AGROW>
        end
        if ~isempty(planeRows)
            local=[cfg.vehicle.L+cfg.vehicle.LF,cfg.vehicle.width/2;cfg.vehicle.L+cfg.vehicle.LF,-cfg.vehicle.width/2; ...
                -cfg.vehicle.LB,-cfg.vehicle.width/2;-cfg.vehicle.LB,cfg.vehicle.width/2];
            qp=allPoses(planeRows(:,1),:);cs=cos(qp(:,3));sn=sin(qp(:,3));cornerViolation=zeros(size(planeRows,1),4);
            for vertex=1:4
                xx=qp(:,1)+cs*local(vertex,1)-sn*local(vertex,2);yy=qp(:,2)+sn*local(vertex,1)+cs*local(vertex,2);
                cornerViolation(:,vertex)=cfg.safe.minClearance+collisionReserve+planeRows(:,4)-planeRows(:,2).*xx-planeRows(:,3).*yy;
            end
            % max(corner violations)<=0 is exactly equivalent to four
            % separate inequalities, without redundant QP rows.
            collision=max(cornerViolation,[],2);
        else
            clearance=RP_BatchedClearance(allPoses,scenario.obstacles,cfg);
            collision=cfg.safe.minClearance+collisionReserve-clearance;
        end
        between=(h(1:end-1)+h(2:end))/2;
        c=[collision;abs(diff(u(:,1)))-.6*between;abs(diff(u(:,2)))-between];
    end
    function [candidate,records]=replay(z)
        [~,commands,totalTime]=decode(z);interval=totalTime*timeFractions;
        candidate=[scenario.qStart,sign(g(1))];state=[scenario.qStart,0];time=0;records=[0,state,commands(1,:)];
        for intervalIndex=1:N
            count=max(2,ceil(interval(intervalIndex)/.04));h=interval(intervalIndex)/count;
            for integrationStep=1:count
                vm=state(4)+.5*h*commands(intervalIndex,2);delta=commands(intervalIndex,1);dh=h*vm*tan(delta)/cfg.vehicle.L;
                mid=state(3)+dh/2;direction=sign(vm);if direction==0,direction=sign(g(intervalIndex));end
                candidate(end,4)=direction;scale=1;if abs(dh)>1e-10,scale=sin(dh/2)/(dh/2);end
                state=[state(1:2)+h*vm*scale*[cos(mid),sin(mid)],state(3)+dh,state(4)+h*commands(intervalIndex,2)];
                candidate(end+1,:)=[state(1:3),direction];time=time+h;records(end+1,:)=[time,state,commands(intervalIndex,:)]; %#ok<AGROW>
            end
        end
    end
    function halt=stop(point,~,~)
        [inequality,equality]=constraints(point);
        if max([0;inequality])<=1e-8&&max(abs(equality))<=1e-4
            auditObjectiveCalls=auditObjectiveCalls+1;value=objective(point);
            feasibleX{end+1}=point;feasibleJ(end+1)=value;
        end
        halt=toc(clock)>=max(.1,seconds-1);
    end
end
