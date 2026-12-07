function [opt, qp] = smooth(path, scenario, cfg, params)
%SMOOTH Sparse spatial QP with fixed body poses at ends/cusps and validation.
% Linearized spatial constraints are a proposal mechanism. Only VALIDATE
% accepts a result. A rejected proposal returns the original physical path.
if nargin<4 || isempty(params), params=struct(); end
opt=path;
[rawOK,rawDetail]=dmu.validate(path,scenario,cfg,struct());
rawClearance=-inf;
if isfield(rawDetail.metrics,'minClearance'), rawClearance=rawDetail.metrics.minClearance; end
qp=struct('available',exist('quadprog','file')==2,'applicable',false,'solverSuccess',false, ...
    'candidateAccepted',false,'fallbackUsed',false,'returnedRaw',true, ...
    'rawFeasible',rawOK,'feasible',false,'trials',0,'exitFlags',[], ...
    'solverMessages',{{}},'validationReasons',{{}},'minClearance',rawClearance, ...
    'status','raw_path_retained','elapsedTime',0,'objectiveBefore',NaN,'objectiveAfter',NaN);
timer=tic;
if ~rawOK
    qp.status='input_path_failed_physical_validation';
    qp.validationReasons=rawDetail.reasons;
    qp.elapsedTime=toc(timer); return;
end
stationary=find(hypot(diff(path(:,1)),diff(path(:,2)))<=1e-9);
if ~isempty(stationary)
    % Optimize continuous moving segments separately. Concatenate whole
    % pieces, retaining BOTH copies of each stationary steering pose.
    starts=[1;stationary+1]; stops=[stationary;size(path,1)];
    rebuilt=zeros(0,5); qp.segmentResults={};
    qp.totalSegments=0; qp.applicableSegments=0;
    qp.solvedSegments=0; qp.acceptedSegments=0;
    for piece=1:numel(starts)
        part=path(starts(piece):stops(piece),:);
        if size(part,1)<2
            rebuilt=[rebuilt;part]; %#ok<AGROW>
            continue;
        end
        subScenario=scenario;
        subScenario.qStart=part(1,1:3); subScenario.qGoal=part(end,1:3);
        [partOpt,subQP]=dmu.smooth(part,subScenario,cfg,params);
        rebuilt=[rebuilt;partOpt]; %#ok<AGROW>
        qp.segmentResults{end+1}=subQP;
        qp.totalSegments=qp.totalSegments+1;
        qp.applicableSegments=qp.applicableSegments+double(subQP.applicable);
        qp.solvedSegments=qp.solvedSegments+double(subQP.applicable && subQP.solverSuccess);
        qp.acceptedSegments=qp.acceptedSegments+double(subQP.candidateAccepted);
        qp.trials=qp.trials+subQP.trials;
        qp.exitFlags=[qp.exitFlags,subQP.exitFlags];
        qp.solverMessages=[qp.solverMessages,subQP.solverMessages];
    end
    [wholeOK,wholeDetail]=dmu.validate(rebuilt,scenario,cfg,struct());
    qp.applicable=qp.applicableSegments>0;
    qp.solverSuccess=qp.applicable && qp.solvedSegments==qp.applicableSegments;
    qp.feasible=qp.solverSuccess;
    qp.anySolverSuccess=qp.solvedSegments>0;
    qp.allSegmentsAccepted=qp.applicable && qp.acceptedSegments==qp.applicableSegments;
    qp.candidateAccepted=wholeOK && qp.acceptedSegments>0;
    qp.returnedRaw=~qp.candidateAccepted;
    qp.fallbackUsed=~qp.allSegmentsAccepted || ~wholeOK;
    if wholeOK
        opt=rebuilt; qp.minClearance=wholeDetail.metrics.minClearance;
        if ~qp.applicable
            qp.status='no_applicable_segment_valid_raw_retained';
        elseif qp.candidateAccepted
            qp.status='segment_qp_validated_stationary_events_preserved';
        else
            qp.status='segment_qp_candidates_rejected_valid_raw_retained';
        end
    else
        opt=path;
        qp.status='segment_qp_rejected_valid_raw_retained';
        qp.validationReasons=wholeDetail.reasons;
    end
    qp.elapsedTime=toc(timer); return;
end
if ~qp.available
    qp.status='quadprog_unavailable_raw_retained';
    qp.fallbackUsed=true; qp.elapsedTime=toc(timer); return;
end
N=size(path,1);
if N<6
    qp.status='too_few_points_for_qp_raw_retained';
    qp.elapsedTime=toc(timer); return;
end
qp.applicable=true;
x0=[path(:,1);path(:,2)];
D2=diff(speye(N),2); D3=diff(speye(N),3);
wr=localParam(params,'wRef',80);
ws=localParam(params,'wSmooth',300);
wj=localParam(params,'wJerk',1000);
Q=wr*speye(N)+ws*(D2'*D2)+wj*(D3'*D3);
H=2*blkdiag(Q,Q)+1e-9*speye(2*N); f=-2*wr*x0;
qp.objectiveBefore=0.5*x0'*H*x0+f'*x0;
% Preserve a small collar at both ends of each signed-gear segment.
cuts=[1;find(diff(path(1:end-1,4))~=0)+1;N];
fixed=[];
for j=1:numel(cuts)-1
    first=cuts(j); last=cuts(j+1);
    fixed=[fixed,first:min(first+2,last),max(first,last-2):last]; %#ok<AGROW>
end
fixed=unique(fixed);
fixedVars=[fixed,N+fixed];
Aeq=sparse(1:numel(fixedVars),fixedVars,ones(size(fixedVars)),numel(fixedVars),2*N);
beq=x0(fixedVars);
clearances=zeros(N,1);
for i=1:N, clearances(i)=dmu.clearance(path(i,1:3),scenario,cfg); end
maxTrials=cfg.qp.maxTrials;
dynamic=true;
if isfield(cfg.qp,'dynamicCorridor'), dynamic=cfg.qp.dynamicCorridor; end
qp.dynamicCorridor=dynamic;
for trial=1:maxTrials
    qp.trials=trial;
    shrink=0.5^(trial-1);
    [A,b]=localConstraints(path,clearances,params,cfg,shrink,dynamic,cuts);
    % Observational data only: actual proposal envelope, not a safety certificate.
    qp.observedEnvelope=struct('path',path,'clearances',clearances,'shrink',shrink,'dynamic',dynamic,'params',params,'A',A,'b',b);
    try
        options=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex');
        [z,fval,exitflag,output]=quadprog(H,f,A,b,Aeq,beq,[],[],x0,options);
        qp.exitFlags(end+1)=exitflag;
        qp.solverMessages{end+1}=output.message;
    catch err
        qp.exitFlags(end+1)=NaN;
        qp.solverMessages{end+1}=[err.identifier ': ' err.message];
        continue;
    end
    if exitflag<=0 || isempty(z) || any(~isfinite(z)), continue; end
    qp.solverSuccess=true; qp.feasible=true;
    cand=path; cand(:,1)=z(1:N); cand(:,2)=z(N+1:end);
    cand=localReconstructBodyStates(cand,path,cuts,fixed);
    [candidateOK,detail]=dmu.validate(cand,scenario,cfg,params);
    qp.observedCandidate=cand;qp.observedCandidatePassed=candidateOK;
    qp.validationReasons{end+1}=detail.reasons;
    if candidateOK
        opt=cand;
        qp.candidateAccepted=true; qp.returnedRaw=false; qp.feasible=true;
        qp.status='qp_candidate_physically_validated';
        qp.minClearance=detail.metrics.minClearance;
        qp.objectiveAfter=fval;
        break;
    end
end
if ~qp.candidateAccepted
    qp.fallbackUsed=true;
    if qp.solverSuccess
        qp.status='qp_candidate_rejected_valid_raw_retained';
    else
        qp.status='qp_solver_failed_valid_raw_retained';
    end
end
qp.elapsedTime=toc(timer);
end

function [A,b]=localConstraints(path,clearances,params,cfg,shrink,dynamic,cuts)
N=size(path,1);
blocks=cell(4*N+2*N,1); bounds=cell(size(blocks)); count=0;
margin=max(cfg.safe.clearance,localParam(params,'bSafe',cfg.safe.clearance));
for i=1:N
    theta=path(i,3); normal=[-sin(theta),cos(theta)]; tangent=[cos(theta),sin(theta)];
    if dynamic
        width=min(0.20,max(0,(clearances(i)-margin)/3));
    else
        width=0.12;
        if isfield(cfg.qp,'fixedWidth'), width=cfg.qp.fixedWidth; end
    end
    width=width*shrink;
    for axis=1:2
        if axis==1, v=normal; halfWidth=width; else, v=tangent; halfWidth=0.12*shrink; end
        row=sparse([1,1],[i,N+i],v,1,2*N);
        center=dot(v,path(i,1:2));
        count=count+1; blocks{count}=[row;-row]; bounds{count}=[center+halfWidth;-center+halfWidth];
    end
end
kmax=min(cfg.limits.maxCurvature,localParam(params,'kappaMax',cfg.limits.maxCurvature));
etamax=min(cfg.limits.maxCurvatureRate,localParam(params,'etaMax',cfg.limits.maxCurvatureRate));
% Linearized normal second/third derivatives. Their exact nonlinear physical
% counterparts are rechecked on the reconstructed candidate after solving.
for seg=1:numel(cuts)-1
    first=cuts(seg); last=cuts(seg+1);
    second=cell(max(0,last-first-1),1); centers=zeros(size(second));
    for i=first+1:last-1
        h0=norm(path(i,1:2)-path(i-1,1:2)); h1=norm(path(i+1,1:2)-path(i,1:2));
        h=(h0+h1)/2;
        coeff=[1/h0,-1/h0-1/h1,1/h1]/h;
        normal=[-sin(path(i,3)),cos(path(i,3))];
        row=sparse(ones(1,6),[i-1,i,i+1,N+i-1,N+i,N+i+1], ...
            [normal(1)*coeff,normal(2)*coeff],1,2*N);
        count=count+1; blocks{count}=[row;-row]; bounds{count}=[kmax;kmax];
        second{i-first}=row; centers(i-first)=i;
    end
    for j=1:numel(second)-1
        h=norm(path(centers(j+1),1:2)-path(centers(j),1:2));
        row=(second{j+1}-second{j})/h;
        count=count+1; blocks{count}=[row;-row]; bounds{count}=[etamax;etamax];
    end
end
A=vertcat(blocks{1:count}); b=vertcat(bounds{1:count});
end

function cand=localReconstructBodyStates(cand,raw,cuts,fixed)
for seg=1:numel(cuts)-1
    first=cuts(seg); last=cuts(seg+1); rows=first:last; g=raw(first,4);
    xy=cand(rows,1:2);
    for j=2:numel(rows)-1
        tangent=xy(j+1,:)-xy(j-1,:);
        cand(rows(j),3)=atan2(g*tangent(2),g*tangent(1));
    end
    cand([first,last],3)=raw([first,last],3);
    dth=atan2(sin(diff(cand(rows,3))),cos(diff(cand(rows,3))));
    ds=hypot(diff(xy(:,1)),diff(xy(:,2)));
    edgeK=dth./(g*max(ds,1e-9));
    if numel(rows)>2
        cand(rows(2:end-1),5)=(edgeK(1:end-1)+edgeK(2:end))/2;
    end
end
% Frozen pose collars include BODY theta and kappa, not merely x and y.
cand(fixed,3:5)=raw(fixed,3:5);
cand(:,4)=raw(:,4);
end

function value=localParam(params,name,fallback)
value=fallback;
if isfield(params,name), value=params.(name); end
end
