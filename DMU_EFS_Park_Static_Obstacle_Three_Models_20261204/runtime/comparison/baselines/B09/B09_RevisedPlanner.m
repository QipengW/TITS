function result=B09_RevisedPlanner(cfg,sc)
% Mirror-target, one-switch LTV optimal-control MIQP adaptation.
% Gurobi absent: bounded quadprog branch-and-bound; no RS fallback is used.
clock=tic;budget=120;if isfield(cfg,'benchmark')&&isfield(cfg.benchmark,'seconds'),budget=cfg.benchmark.seconds;end
raw=[];best=[];records={};bestCost=inf;
for radius=cfg.vehicle.Rmin+[.005,.3,.7]
    if toc(clock)>=budget,break;end
    tail=B03_GoalOutArc(radius,cfg,sc);if isempty(tail),continue;end
    switchX=tail(1,1);count=max(2,ceil(abs(switchX-sc.qStart(1))/.1));
    prefix=[linspace(sc.qStart(1),switchX,count)',repmat(sc.qStart(2),count,1),zeros(count,1),ones(count,1)];
    if abs(WrapToPiLocal(sc.qStart(3)))>1e-8
        [checkedPrefix,geometricPrefix]=RP_DubinsReference(sc.qStart,[switchX,sc.qStart(2),0],sc,cfg);
        prefix=checkedPrefix;if isempty(prefix),prefix=geometricPrefix;end
        if isempty(prefix),continue;end
    end
    seed=[prefix(1:end-1,:);tail];if isempty(raw),raw=seed;end
    virtual=seed(:,1:3);after=find(seed(:,4)<0,1,'first');
    virtual(after:end,1)=2*switchX-virtual(after:end,1);virtual(after:end,3)=-virtual(after:end,3);
    s=[0;cumsum(hypot(diff(virtual(:,1)),diff(virtual(:,2))))];[s,keep]=unique(s,'stable');virtual=virtual(keep,:);
    % Paper Table II: dt=.1s, tau_a=.3s, tau_delta=.1s. The former 40-node
    % stretched horizon made Euler motion incompatible with exact geometry.
    % Extend N, not dt, when the common 1m/s cap needs a longer horizon.
    switchS=sum(hypot(diff(prefix(:,1)),diff(prefix(:,2))));h=.1;T=max(20,s(end)/.7+4);N=ceil(T/h);T=N*h;
    switchIndex=max(2,min(N,round(N*switchS/s(end))+1));
    left=linspace(0,switchS,switchIndex)';right=linspace(switchS,s(end),N-switchIndex+2)';sample=[left;right(2:end)];qref=interp1(s,virtual,sample);
    X=zeros(6,N+1);X([1,4,5],:)=qref';
    referenceDistance=hypot(diff(qref(:,1)),diff(qref(:,2)));referenceHeading=WrapToPiLocal(diff(qref(:,3)));
    X(2,:)=[referenceDistance/h;referenceDistance(end)/h]';X(2,:)=min(1,X(2,:));X(2,[1,switchIndex,end])=0;
    referenceCurvature=2*sin(referenceHeading/2)./max(referenceDistance,1e-10);
    X(6,:)=[atan(cfg.vehicle.L*referenceCurvature);0]';X(6,:)=max(-cfg.vehicle.deltaMax,min(cfg.vehicle.deltaMax,X(6,:)));X(6,[1,end])=0;
    X(3,:)=[diff(X(2,:))/h,0];X(3,:)=max(-.6,min(.6,X(3,:)));X(3,[1,switchIndex,end])=0;
    seedState=X;active=zeros(0,3);iterationLogs={};candidate=[];objective=inf;
    for iteration=1:8
        remaining=budget-toc(clock);if remaining<1,break;end
        [H,f,A,b,Aeq,beq,lb,ub,indices,warmBinary]=formulate(X,switchX,switchIndex,h,active,sc,cfg,seedState);
        solution=B09_MIQPBranchBound(H,f,A,b,Aeq,beq,lb,ub,indices,remaining,warmBinary);
        iterationLogs{end+1}=solution; %#ok<AGROW>
        if isempty(solution.x),break;end
        X=reshape(solution.x(1:6*(N+1)),6,N+1);physical=X([1,4,5],:)';
        physical(switchIndex:end,1)=2*switchX-physical(switchIndex:end,1);
        physical(switchIndex:end,3)=-physical(switchIndex:end,3);
        gear=ones(N+1,1);gear(switchIndex:end)=-1;candidate=[physical,gear];
        new=zeros(0,3);
        for i=1:N+1
            fractions=0;if i<=N,fractions=[0,.25,.5,.75];end
            for fraction=fractions
                next=min(i+1,N+1);pose=(1-fraction)*physical(i,:)+fraction*physical(next,:);
                for j=1:size(sc.obstacles,1)
                    if ComputeVehicleClearance(pose,sc.obstacles(j,:),cfg)<cfg.safe.minClearance,new=[new;i,j,fraction];end %#ok<AGROW>
                end
            end
        end
        active=unique([active;new],'rows');objective=solution.objective;
        if isempty(new)
            [audit,~,~,witness]=B09_CertifyPath(candidate,sc,cfg);
            if ~isempty(witness),active=unique([active;witness],'rows');end
            if audit && objective<bestCost,best=candidate;bestCost=objective;end
            if audit,break;end
        end
    end
    records{end+1}=struct('switchX',switchX,'switchIndex',switchIndex,'virtualState',X, ...
        'timeStep',h,'activeCollisionSteps',active,'solverLogs',{iterationLogs},'candidate',candidate,'objective',objective); %#ok<AGROW>
end
extra=struct('nativeRawPath',raw,'nativeOptimizedPath',best,'records',{records},'selectedObjective',bestCost, ...
    'runtimeBudgetSeconds',budget,'mirrorConvention','vertical x=switchX; x_phys=2*switchX-x_virtual, theta_phys=-theta_virtual, gear=-1 after switch', ...
    'reproductionStatus','One-switch LTV MIQP mechanism adaptation; exact actuator discretization and custom bounded B&B; not Gurobi-equivalent full paper reproduction');
result=CM_FinalizeResult('B09-mirror one-switch MIQP adaptation',best,sc,cfg,extra,toc(clock));
end

function [H,f,A,b,Aeq,beq,lb,ub,binary,warmBinary]=formulate(ref,mirror,K,h,active,sc,cfg,seedState)
N=size(ref,2)-1;nX=6*(N+1);n0=nX+2*N;nb=size(active,1)*24;n=n0+nb;
H=speye(n)*1e-9;f=zeros(n,1);A=sparse(0,n);b=[];Aeq=sparse(6*N+18,n);beq=zeros(6*N+18,1);
desired=[2*mirror-sc.qGoal(1);0;0;sc.qGoal(2);-sc.qGoal(3);0];Q=diag([1,1,.1,1,4,.1]);
for i=1:N+1,ix=(i-1)*6+(1:6);H(ix,ix)=2*Q;f(ix)=-2*Q*desired;end
for i=1:N
    ix=(i-1)*6+(1:6);next=i*6+(1:6);iu=nX+(i-1)*2+(1:2);theta=ref(5,i);v=ref(2,i);delta=ref(6,i);
    M=eye(6);M(1,2)=h*cos(theta);M(1,5)=-h*v*sin(theta);M(4,2)=h*sin(theta);M(4,5)=h*v*cos(theta);
    M(5,2)=h*tan(delta)/cfg.vehicle.L;M(5,6)=h*v/(cfg.vehicle.L*cos(delta)^2);M(2,3)=h;
    affine=zeros(6,1);affine(1)=h*v*theta*sin(theta);affine(4)=-h*v*theta*cos(theta);affine(5)=-h*v*delta/(cfg.vehicle.L*cos(delta)^2);
    accelerationDelay=.3;steeringDelay=.1;
    M(3,3)=1-h/accelerationDelay;M(6,6)=1-h/steeringDelay;B=zeros(6,2);B(3,1)=h/accelerationDelay;B(6,2)=h/steeringDelay;
    rows=(i-1)*6+(1:6);Aeq(rows,ix)=-M;Aeq(rows,next)=eye(6);Aeq(rows,iu)=-B;beq(rows)=affine;
    H(iu,iu)=.1*eye(2);
end
first=[sc.qStart(1);0;0;sc.qStart(2);sc.qStart(3);0];
Aeq(6*N+(1:6),1:6)=eye(6);beq(6*N+(1:6))=first;
Aeq(6*N+(7:12),N*6+(1:6))=eye(6);beq(6*N+(7:12))=desired;
at=(K-1)*6+(1:6);Aeq(6*N+13,at(1))=1;beq(6*N+13)=mirror;
Aeq(6*N+14,at(2))=1;Aeq(6*N+15,at(5))=1;
Aeq(6*N+16,at(3))=1;
% Drop unused all-zero equality rows rather than invent boundary conditions.
valid=any(Aeq,2);Aeq=Aeq(valid,:);beq=beq(valid);
lb=-inf(n,1);ub=inf(n,1);
for i=1:N+1
    ix=(i-1)*6+(1:6);lb(ix)=[-20;0;-.6;sc.bounds(3)-5;-pi/2-.3;-cfg.vehicle.deltaMax];ub(ix)=[30;1;.6;sc.bounds(4)+5;pi/2;cfg.vehicle.deltaMax];
    if i<K,ub(ix(1))=mirror;elseif i>K,lb(ix(1))=mirror;end
end
for i=1:N,iu=nX+(i-1)*2+(1:2);lb(iu)=[-.6;-cfg.vehicle.deltaMax];ub(iu)=[.6;cfg.vehicle.deltaMax];end
for i=1:N
    ix=(i-1)*6+(1:6);next=i*6+(1:6);
    for state=[3,6]
        row=zeros(1,n);row(next(state))=1;row(ix(state))=-1;
        cap=h;if state==6,cap=.6*h;end
        A=[A;row;-row];b=[b;cap;cap]; %#ok<AGROW>
    end
end
binary=n0+(1:nb);lb(binary)=0;ub(binary)=1;warmBinary=zeros(nb,1);
local=[cfg.vehicle.L+cfg.vehicle.LF,cfg.vehicle.width/2;cfg.vehicle.L+cfg.vehicle.LF,-cfg.vehicle.width/2; ...
    -cfg.vehicle.LB,cfg.vehicle.width/2;-cfg.vehicle.LB,-cfg.vehicle.width/2;0,cfg.vehicle.width/2;0,-cfg.vehicle.width/2];
Mbig=100;
for a=1:size(active,1)
    i=active(a,1);j=active(a,2);fraction=active(a,3);next=min(i+1,N+1);ix=(i-1)*6+(1:6);nextIx=(next-1)*6+(1:6);
    theta=(1-fraction)*ref(5,i)+fraction*ref(5,next);obs=sc.obstacles(j,:);margin=cfg.safe.minClearance+1e-4;
    box=[min(obs([1 3]))-margin,max(obs([1 3]))+margin, ...
        min(obs([2 4]))-margin,max(obs([2 4]))+margin];
    for point=1:6
        l=local(point,1);w=local(point,2);sx=1;st=1;cx=0;
        if i>=K,sx=-1;st=-1;cx=2*mirror;end
        angle=st*theta;dx=st*(-l*sin(angle)-w*cos(angle));dy=st*(l*cos(angle)-w*sin(angle));
        vx=zeros(1,n);vy=vx;vx(ix(1))=sx*(1-fraction);vx(nextIx(1))=vx(nextIx(1))+sx*fraction;
        vx(ix(5))=dx*(1-fraction);vx(nextIx(5))=vx(nextIx(5))+dx*fraction;
        vy(ix(4))=1-fraction;vy(nextIx(4))=vy(nextIx(4))+fraction;vy(ix(5))=dy*(1-fraction);vy(nextIx(5))=vy(nextIx(5))+dy*fraction;
        constX=cx+l*cos(angle)-w*sin(angle)-dx*theta;constY=l*sin(angle)+w*cos(angle)-dy*theta;
        z=n0+(a-1)*24+(point-1)*4+(1:4);
        basis=(1-fraction)*seedState(:,i)+fraction*seedState(:,next);basisAngle=st*basis(5);basisX=sx*basis(1)+cx+l*cos(basisAngle)-w*sin(basisAngle);basisY=basis(4)+l*sin(basisAngle)+w*cos(basisAngle);
        [~,side]=max([box(1)-basisX,basisX-box(2),box(3)-basisY,basisY-box(4)]);
        warmBinary((a-1)*24+(point-1)*4+side)=1;
        rows=[vx;-vx;vy;-vy];rhs=[box(1)+Mbig-constX;-box(2)+Mbig+constX;box(3)+Mbig-constY;-box(4)+Mbig+constY];
        for k=1:4,rows(k,z(k))=Mbig;end
        sumrow=zeros(1,n);sumrow(z)=-1;A=[A;rows;sumrow];b=[b;rhs;-1]; %#ok<AGROW>
    end
end
end
