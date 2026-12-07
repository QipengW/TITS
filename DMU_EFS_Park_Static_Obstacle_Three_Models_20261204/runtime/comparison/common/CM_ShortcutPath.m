function out=CM_ShortcutPath(path,scenario,cfg)
%CM_SHORTCUTPATH Dijkstra/visibility-style shortcut of a feasible path.
path=CM_EnsurePath4(path,1); if size(path,1)<4,out=path;return;end
keep=1; i=1; N=size(path,1);
while i<N
    j=N; ok=false;
    while j>i+1
        if localConnect(path(i,:),path(j,:),scenario,cfg),ok=true;break;end
        j=j-1;
    end
    if ~ok,j=i+1;end
    keep(end+1)=j; i=j; %#ok<AGROW>
end
p=path(keep,:); out=CM_ResamplePath(p,max(50,round(1.2*size(p,1))));
end
function ok=localConnect(a,b,scenario,cfg)
N=max(5,ceil(norm(a(1:2)-b(1:2))/0.15)); t=linspace(0,1,N)'; xy=(1-t).*a(1:2)+t.*b(1:2); th=WrapToPiLocal((1-t).*a(3)+t.*b(3)); ok=true;
for k=1:N,if ComputeVehicleClearance([xy(k,:) th(k)],scenario.obstacles,cfg)<cfg.safe.minClearance,ok=false;return;end,end
end
