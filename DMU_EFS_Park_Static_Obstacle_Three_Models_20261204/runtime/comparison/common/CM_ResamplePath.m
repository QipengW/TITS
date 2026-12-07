function out = CM_ResamplePath(path, N)
%CM_RESAMPLEPATH Arc-length resampling while preserving heading/direction.
path = CM_EnsurePath4(path,1);
if isempty(path) || size(path,1)<2, out=path; return; end
s=[0;cumsum(hypot(diff(path(:,1)),diff(path(:,2))))];
[s,ia]=unique(s,'stable'); p=path(ia,:);
if numel(s)<2 || s(end)<1e-8, out=repmat(p(1,:),N,1); return; end
sq=linspace(0,s(end),N)';
out=zeros(N,4);
out(:,1)=interp1(s,p(:,1),sq,'pchip');
out(:,2)=interp1(s,p(:,2),sq,'pchip');
th=unwrap(p(:,3)); out(:,3)=WrapToPiLocal(interp1(s,th,sq,'linear'));
dir=sign(p(:,4)); dir(dir==0)=1; out(:,4)=interp1(s,dir,sq,'nearest').*[diff(sq);sq(end)-sq(end-1)];
end
