function solution=B09_MIQPBranchBound(H,f,A,b,Aeq,beq,lb,ub,binary,seconds,warmBinary)
% Small bounded MIQP branch-and-bound using convex quadprog relaxations.
% Explicit fallback when Gurobi is absent; no optimality claim on timeout.
clock=tic;opts=optimoptions('quadprog','Display','off','MaxIterations',500);
queue={struct('lb',lb,'ub',ub,'bound',-inf)};incumbent=inf;best=[];nodes=0;relaxationFailures=0;
warmStartAccepted=false;warmStartAttempted=nargin>=11&&numel(warmBinary)==numel(binary)&&~isempty(binary);
if warmStartAttempted
    warmLower=lb;warmUpper=ub;warmLower(binary)=round(warmBinary);warmUpper(binary)=round(warmBinary);
    [candidate,cost,flag]=quadprog(H,f,A,b,Aeq,beq,warmLower,warmUpper,[],opts);nodes=nodes+1;
    if flag>0&&~isempty(candidate)
        best=candidate;incumbent=cost;warmStartAccepted=true;
    end
end
while ~isempty(queue)&&toc(clock)<seconds&&nodes<500
    bounds=cellfun(@(x)x.bound,queue);[~,index]=min(bounds);node=queue{index};queue(index)=[];
    if node.bound>=incumbent-1e-8,continue;end
    [x,J,flag]=quadprog(H,f,A,b,Aeq,beq,node.lb,node.ub,[],opts);nodes=nodes+1;
    if flag<=0||isempty(x),relaxationFailures=relaxationFailures+1;continue;end
    if J>=incumbent-1e-8,continue;end
    fraction=abs(x(binary)-round(x(binary)));[gap,k]=max(fraction);
    if isempty(gap)||gap<=1e-7
        best=x;incumbent=J;continue;
    end
    variable=binary(k);left=node;right=node;left.ub(variable)=floor(x(variable));right.lb(variable)=ceil(x(variable));
    left.bound=J;right.bound=J;
    if left.lb(variable)<=left.ub(variable),queue{end+1}=left;end %#ok<AGROW>
    if right.lb(variable)<=right.ub(variable),queue{end+1}=right;end %#ok<AGROW>
end
optimal=isempty(queue)&&~isempty(best)&&relaxationFailures==0;
lower=-inf;if ~isempty(queue),lower=min(cellfun(@(x)x.bound,queue));elseif ~isempty(best),lower=incumbent;end
if relaxationFailures>0,lower=-inf;end
solution=struct('x',best,'objective',incumbent,'nodes',nodes,'openNodes',numel(queue), ...
    'warmStartAttempted',warmStartAttempted,'warmStartAccepted',warmStartAccepted, ...
    'relaxationFailures',relaxationFailures,'optimalWithinSolvedModel',optimal,'lowerBound',lower, ...
    'elapsedTime',toc(clock),'solver','bounded quadprog branch-and-bound, max 500 nodes', ...
    'limitation','quadprog failure/iteration limit is not a proof of infeasibility; no Gurobi-equivalent performance claim');
end
