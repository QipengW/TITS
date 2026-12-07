function [optimized,info]=B07_GraphOptimize(raw,sc,cfg,seconds)
% Directed-graph shortest-path optimization over kinematically checked edges.
clock=tic;idx=unique(round(linspace(1,size(raw,1),min(24,size(raw,1)))));N=numel(idx);
distance=inf(1,N);distance(1)=0;parent=zeros(1,N);edge=cell(N,N);evaluations=0;shortcuts=0;
for j=2:N
    segment=raw(idx(j-1):idx(j),:);edge{j-1,j}=segment;
    distance(j)=distance(j-1)+cost(segment);parent(j)=j-1;
    for i=1:j-2
        if toc(clock)>=seconds,break;end
        [candidate,w]=RP_RSConnect(raw(idx(i),1:3),raw(idx(j),1:3),sc,cfg,4);evaluations=evaluations+w;
        if isempty(candidate),continue;end
        value=distance(i)+cost(candidate);
        if value<distance(j)-1e-8,distance(j)=value;parent(j)=i;edge{i,j}=candidate;shortcuts=shortcuts+1;end
    end
end
parts={};j=N;while parent(j)>0,parts=[{edge{parent(j),j}},parts];j=parent(j);end %#ok<AGROW>
optimized=raw;
if ~isempty(parts)
    optimized=parts{1};for j=2:numel(parts),p=parts{j};optimized(end,4)=p(1,4);optimized=[optimized;p(2:end,:)];end %#ok<AGROW>
end
info=struct('initialCost',cost(raw),'finalCost',cost(optimized),'acceptedShortcuts',shortcuts, ...
    'rsCandidateEvaluations',evaluations,'vertices',N,'elapsedTime',toc(clock), ...
    'adaptation','Acyclic solution-order graph; not the full paper interesting-configuration graph');
end
function value=cost(p)
value=sum(hypot(diff(p(:,1)),diff(p(:,2))))/.7+2*sum(diff(sign(p(:,4)))~=0);
end
