function path = CM_PathHeading(xy,dir)
%CM_PATHHEADING Convert XY samples to [x y vehicle_heading signed_step].
% For reverse motion (dir<0), the vehicle heading is opposite to the
% geometric path tangent, while the signed step remains negative.
if nargin<2, dir=1; end
N=size(xy,1); if isscalar(dir),dir=repmat(sign(dir),N,1);else,dir=sign(dir(:));if numel(dir)~=N,error('dir must be scalar or N-by-1.');end,end;dir(dir==0)=1;
path=zeros(N,4);path(:,1:2)=xy;if N<2,path(:,4)=dir;return;end
dx=[diff(xy(:,1));xy(end,1)-xy(end-1,1)];dy=[diff(xy(:,2));xy(end,2)-xy(end-1,2)];theta=atan2(dy,dx);theta(dir<0)=theta(dir<0)+pi;theta=WrapToPiLocal(theta);ds=hypot(dx,dy);path(:,3)=theta;path(:,4)=dir.*max(ds,1e-4);
end
