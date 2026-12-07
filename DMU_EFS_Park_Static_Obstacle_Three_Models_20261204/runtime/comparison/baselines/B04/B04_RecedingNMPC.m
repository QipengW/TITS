function [path,info]=B04_RecedingNMPC(reference,sc,cfg,seconds)
% Hybrid receding-horizon NMPC. Gear sections stop before switching; steering
% at rest is optimized with acceleration locked to zero. Moving spatial-rate
% constraints and all actuator bounds remain active. No seed-specific logic.
clock=tic;H=5;dt=.35;vPlan=.5;
s=[0;cumsum(hypot(diff(reference(:,1)),diff(reference(:,2))))];[s,keep]=unique(s,'last');p=reference(keep,:);
baseGear=sign(p(:,4));baseGear(baseGear==0)=1;cusps=find(diff(baseGear)~=0)+1;
sq=sort([linspace(0,s(end),max(20,ceil(s(end)/.07)+1))';s(cusps)]);sq=sq([true;diff(sq)>1e-10]);
ref=[interp1(s,p(:,1:2),sq),interp1(s,unwrap(p(:,3)),sq),sign(interp1(s,baseGear,sq,'previous'))];ref(ref(:,4)==0,4)=1;
boundary=unique([1;find(diff(ref(:,4))~=0)+1;size(ref,1)]);section=1;pointer=1;
refDistance=hypot(diff(ref(:,1)),diff(ref(:,2)));refK=2*sin(diff(ref(:,3))/2)./(ref(1:end-1,4).*max(refDistance,1e-12));refK=[refK;refK(end)];
state=[sc.qStart,0];last=[0,0];warm=zeros(H,2);records=[0,state,last];path=[sc.qStart,ref(1,4),0];
logs=zeros(0,8);completed=false;evaluations=0;calls=0;applications=0;stopCaptures=0;stationarySolves=0;staticMode=false;currentGear=ref(1,4);
maxSteps=ceil(6*s(end)/(vPlan*dt))+100;
opts=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',60, ...
    'MaxFunctionEvaluations',3000,'ConstraintTolerance',1e-5,'OutputFcn',@stop);
for step=1:maxSteps
    if toc(clock)>=seconds,break;end
    endpoint=boundary(section+1);currentGear=ref(boundary(section),4);
    look=pointer:min(endpoint,pointer+40);dist=sum((ref(look,1:2)-state(1:2)).^2,2)+.2*WrapToPiLocal(ref(look,3)-state(3)).^2;
    [~,nearest]=min(dist);pointer=look(nearest);
    atEnd=norm(state(1:2)-ref(endpoint,1:2))<=.035 && abs(WrapToPiLocal(state(3)-ref(endpoint,3)))<=deg2rad(.8);
    desiredDelta=atan(cfg.vehicle.L*refK(min(pointer,endpoint-1)));
    nearRef=norm(state(1:2)-ref(pointer,1:2))<.04 && abs(WrapToPiLocal(state(3)-ref(pointer,3)))<deg2rad(1);
    wantsStationary=nearRef&&abs(desiredDelta-last(2))>.03;
    if (atEnd||wantsStationary)&&abs(state(4))<.01&&abs(state(4))>1e-10
        capture=-state(4)/dt;
        if abs(capture)<=.6&&abs(capture-last(1))<=dt+1e-10
            apply([capture,last(2)]);state(4)=0;records(end,5)=0;stopCaptures=stopCaptures+1;continue;
        end
    end
    finalSettling=false;
    if atEnd&&abs(state(4))<=1e-10
        if section==numel(boundary)-1
            finalSettling=true;desiredDelta=0;
            if abs(last(2))<=.003&&abs(last(1))<=.01
                staticMode=true;apply([0,0]);completed=true;break;
            end
        else
            section=section+1;pointer=boundary(section);endpoint=boundary(section+1);currentGear=ref(pointer,4);
            desiredDelta=atan(cfg.vehicle.L*refK(min(pointer,endpoint-1)));warm(:,1)=0;
        end
    end
    staticMode=abs(state(4))<=1e-10&&(nearRef||finalSettling)&&(abs(desiredDelta-last(2))>.003||finalSettling);
    if staticMode
        target=repmat([state(1:3),currentGear],H,1);targetV=zeros(H,1);targetDelta=desiredDelta*ones(H,1);
        warm(:,1)=0;stationarySolves=stationarySolves+1;
    else
        wanted=sq(pointer)+(1:H)'*vPlan*dt;index=zeros(H,1);
        for horizonStep=1:H,[~,index(horizonStep)]=min(abs(sq(1:endpoint)-min(sq(endpoint),wanted(horizonStep))));end
        index=max(pointer,index);target=ref(index,:);remaining=max(0,sq(endpoint)-sq(index));
        targetV=currentGear*min(vPlan,sqrt(2*.3*remaining));targetDelta=atan(cfg.vehicle.L*refK(index));
    end
    before=objective(warm(:));lb=[-.6*ones(H,1);-cfg.vehicle.deltaMax*ones(H,1)];ub=-lb;
    if staticMode,lb(1:H)=0;ub(1:H)=0;end
    A=zeros(6*H,2*H);b=zeros(6*H,1);lowerSpeed=min(0,currentGear);upperSpeed=max(0,currentGear);
    for horizonStep=1:H
        da=zeros(1,2*H);dd=da;da(horizonStep)=1;dd(H+horizonStep)=1;
        if horizonStep>1,da(horizonStep-1)=-1;dd(H+horizonStep-1)=-1;pa=0;pd=0;else,pa=last(1);pd=last(2);end
        rows=(horizonStep-1)*6+(1:6);A(rows(1:4),:)=[da;-da;dd;-dd];b(rows(1:4))=[dt+pa;dt-pa;.6*dt+pd;.6*dt-pd];
        A(rows(5),1:horizonStep)=dt;A(rows(6),1:horizonStep)=-dt;b(rows(5:6))=[upperSpeed-state(4);state(4)-lowerSpeed];
    end
    [decision,J,flag,output]=fmincon(@objective,warm(:),A,b,[],[],lb,ub,@constraints,opts);
    [c,~]=constraints(decision);violation=max([0;c;A*decision-b;lb-decision;decision-ub]);calls=calls+1;evaluations=evaluations+output.funcCount;
    logs(end+1,:)=[step,before,J,flag,output.iterations,output.funcCount,violation,staticMode]; %#ok<AGROW>
    if flag<0||violation>1e-4,break;end
    control=reshape(decision,H,2);apply(control(1,:));warm=[control(2:end,:);control(end,:)];
end
candidate=path;if ~completed,path=[];end
info=struct('solver','fmincon SQP hybrid receding horizon','horizon',H,'dt',dt,'nominalSpeed',vPlan, ...
    'solverCalls',calls,'functionEvaluations',evaluations,'solverLog',logs,'trajectory',records, ...
    'columns',{{'t','x','y','theta','v','a','steer'}},'candidate',candidate,'completed',completed, ...
    'stopCaptureCount',stopCaptures,'stationarySteeringSolves',stationarySolves,'referenceSections',numel(boundary)-1, ...
    'elapsedTime',toc(clock),'adaptation','Hybrid gear-section reference tracking NMPC with explicit stationary steering; not paper full-horizon IPOPT formulation');
    function apply(action)
        % Numerical feasibility restoration at the executed first action,
        % independent of seed. Optimizer tolerances must not relax physics.
        action(1)=max(-.6,min(.6,max(last(1)-dt,min(last(1)+dt,action(1)))));
        action(2)=max(-cfg.vehicle.deltaMax,min(cfg.vehicle.deltaMax,max(last(2)-.6*dt,min(last(2)+.6*dt,action(2)))));
        D=abs((2*state(4)+dt*action(1))*dt/2);
        if ~staticMode
            oldK=tan(last(2))/cfg.vehicle.L;newK=tan(action(2))/cfg.vehicle.L;
            newK=max(oldK-.8*D,min(oldK+.8*D,newK));action(2)=atan(cfg.vehicle.L*newK);
        end
        nextState=propagate(state,action,last,1);displacement=nextState(1:2)-state(1:2);
        direction=sign(dot(displacement,[cos(state(3)),sin(state(3))]));if direction==0,direction=currentGear;end
        path(end,4)=direction;path(end+1,:)=[nextState(1:3),direction,tan(action(2))/cfg.vehicle.L];
        state=nextState;last=action;applications=applications+1;records(end+1,:)=[applications*dt,state,last];
    end
    function nextState=propagate(q,action,previous,fraction)
        h=dt*fraction;vnext=q(4)+h*action(1);D=(q(4)+vnext)*h/2;
        k=tan((previous(2)+action(2))/2)/cfg.vehicle.L;dh=D*k;
        if abs(k)<1e-12,xy=q(1:2)+D*[cos(q(3)),sin(q(3))];
        else,xy=q(1:2)+[(sin(q(3)+dh)-sin(q(3)))/k,(-cos(q(3)+dh)+cos(q(3)))/k];end
        nextState=[xy,WrapToPiLocal(q(3)+dh),vnext];
    end
    function J=objective(z)
        commands=reshape(z,H,2);q=state;previous=last;J=0;
        for prediction=1:H
            q=propagate(q,commands(prediction,:),previous,1);
            J=J+200*sum((q(1:2)-target(prediction,1:2)).^2)+400*WrapToPiLocal(q(3)-target(prediction,3))^2 ...
                +20*(q(4)-targetV(prediction))^2+.1*sum(commands(prediction,:).^2)+.25*sum((commands(prediction,:)-previous).^2);
            weight=.5;if staticMode,weight=30;end
            J=J+weight*(commands(prediction,2)-targetDelta(prediction))^2;previous=commands(prediction,:);
        end
        J=J+2000*sum((q(1:2)-target(end,1:2)).^2)+1000*WrapToPiLocal(q(3)-target(end,3))^2;
    end
    function [c,eq]=constraints(z)
        commands=reshape(z,H,2);q=state;previous=last;poses=zeros(4*H,3);spatial=zeros(H,1);stopping=zeros(H,1);
        for prediction=1:H
            for substep=1:4,intermediate=propagate(q,commands(prediction,:),previous,substep/4);poses((prediction-1)*4+substep,:)=intermediate(1:3);end
            nextState=propagate(q,commands(prediction,:),previous,1);D=abs((q(4)+nextState(4))*dt/2);
            if ~staticMode,spatial(prediction)=abs(tan(commands(prediction,2))-tan(previous(2)))/cfg.vehicle.L-.8*D;end
            % A feasible future stop must remain available before a cusp.
            % With |a|<=.6 and |jerk|<=1, this conservative S-curve envelope
            % includes removal of any acceleration along the current gear.
            speed=max(0,currentGear*nextState(4));positiveAccel=max(0,currentGear*commands(prediction,1));
            afterReaction=speed+.5*positiveAccel^2;
            stopDistance=speed*positiveAccel+positiveAccel^3/3+afterReaction^2/1.2+.3*afterReaction;
            stopping(prediction)=stopDistance-norm(nextState(1:2)-ref(endpoint,1:2));
            q=nextState;previous=commands(prediction,:);
        end
        c=[cfg.safe.minClearance+1e-4-RP_BatchedClearance(poses,sc.obstacles,cfg);spatial;stopping];eq=[];
    end
    function halt=stop(~,~,~),halt=toc(clock)>=seconds;end
end
