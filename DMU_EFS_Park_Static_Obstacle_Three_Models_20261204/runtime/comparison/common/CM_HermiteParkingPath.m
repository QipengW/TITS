function path=CM_HermiteParkingPath(poses,N,directions)
%CM_HERMITEPARKINGPATH Piecewise cubic-Hermite geometric path through poses.
% poses: Kx3. directions optional K-1 signs.
if nargin<2||isempty(N),N=120;end
K=size(poses,1); if nargin<3||isempty(directions),directions=ones(K-1,1);end
parts=cell(K-1,1); each=max(12,ceil(N/(K-1)));
for s=1:K-1
    p0=poses(s,1:2);p1=poses(s+1,1:2);L=norm(p1-p0);m0=L*0.55*[cos(poses(s,3)) sin(poses(s,3))]*directions(s);m1=L*0.55*[cos(poses(s+1,3)) sin(poses(s+1,3))]*directions(s);
    u=linspace(0,1,each)'; h00=2*u.^3-3*u.^2+1;h10=u.^3-2*u.^2+u;h01=-2*u.^3+3*u.^2;h11=u.^3-u.^2;
    xy=h00.*p0+h10.*m0+h01.*p1+h11.*m1; part=CM_PathHeading(xy,directions(s));part(1,3)=poses(s,3);part(end,3)=poses(s+1,3); parts{s}=part;
end
path=parts{1};for s=2:numel(parts),path=[path;parts{s}(2:end,:)];end
path=CM_ResamplePath(path,N); path(1,1:3)=poses(1,:);path(end,1:3)=poses(end,:);
end
