function path=B11_HermiteApproach(startPose,endPose,n,tension)
%B11_HERMITEAPPROACH Cubic lane approach with tunable endpoint tangents.
u=linspace(0,1,n)';
p0=startPose(1:2);p1=endPose(1:2);L=norm(p1-p0);
m0=tension*L*[cos(startPose(3)),sin(startPose(3))];
m1=tension*L*[cos(endPose(3)),sin(endPose(3))];
h00=2*u.^3-3*u.^2+1;h10=u.^3-2*u.^2+u;
h01=-2*u.^3+3*u.^2;h11=u.^3-u.^2;
xy=h00.*p0+h10.*m0+h01.*p1+h11.*m1;
dh00=6*u.^2-6*u;dh10=3*u.^2-4*u+1;
dh01=-6*u.^2+6*u;dh11=3*u.^2-2*u;
tangent=dh00.*p0+dh10.*m0+dh01.*p1+dh11.*m1;
theta=atan2(tangent(:,2),tangent(:,1));
ds=[hypot(diff(xy(:,1)),diff(xy(:,2)));0];
if n>1,ds(end)=ds(end-1);end
path=[xy,theta,max(ds,1e-4)];
path(1,1:3)=startPose;path(end,1:3)=endPose;
end
