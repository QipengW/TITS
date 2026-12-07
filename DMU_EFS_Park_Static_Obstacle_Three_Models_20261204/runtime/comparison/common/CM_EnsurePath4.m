function path = CM_EnsurePath4(path, defaultDir)
%CM_ENSUREPATH4 Ensure path is [x y theta signed_step].
if nargin < 2, defaultDir = 1; end
if isempty(path), path = zeros(0,4); return; end
if size(path,2) < 3
    th = atan2([diff(path(:,2));0],[diff(path(:,1));0]);
    if numel(th)>1, th(end)=th(end-1); end
    path(:,3)=th;
end
if size(path,2) < 4
    ds = [hypot(diff(path(:,1)),diff(path(:,2)));0];
    if numel(ds)>1, ds(end)=ds(end-1); end
    path(:,4)=defaultDir.*max(ds,1e-4);
end
end
