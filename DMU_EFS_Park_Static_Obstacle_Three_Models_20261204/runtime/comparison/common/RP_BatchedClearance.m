function clearance=RP_BatchedClearance(path,obstacles,cfg)
% Exact rectangle/line-segment distance in the body frame, vectorized poses.
% Independent public continuous certification remains mandatory.
n=size(path,1);m=size(obstacles,1);clearance=inf(n,1);if n==0||m==0,return;end
c=cos(path(:,3));s=sin(path(:,3));
ax=obstacles(:,1)'-path(:,1);ay=obstacles(:,2)'-path(:,2);
bx=obstacles(:,3)'-path(:,1);by=obstacles(:,4)'-path(:,2);
A=c.*ax+s.*ay;B=-s.*ax+c.*ay;C=c.*bx+s.*by;D=-s.*bx+c.*by;
xlo=-cfg.vehicle.LB;xhi=cfg.vehicle.L+cfg.vehicle.LF;ylo=-cfg.vehicle.width/2;yhi=-ylo;
dx=C-A;dy=D-B;den=dx.^2+dy.^2;
distance=min(hypot(max(max(xlo-A,0),A-xhi),max(max(ylo-B,0),B-yhi)), ...
    hypot(max(max(xlo-C,0),C-xhi),max(max(ylo-D,0),D-yhi)));
for x=[xlo,xhi]
    for y=[ylo,yhi]
        t=max(0,min(1,((x-A).*dx+(y-B).*dy)./max(den,realmin)));
        distance=min(distance,hypot(x-A-t.*dx,y-B-t.*dy));
    end
end
lo=zeros(n,m);hi=ones(n,m);possible=true(n,m);
for dim=1:2
    if dim==1,a=A;v=dx;lower=xlo;upper=xhi;else,a=B;v=dy;lower=ylo;upper=yhi;end
    parallel=abs(v)<1e-14;possible=possible&(~parallel|(a>=lower&a<=upper));
    safe=v;safe(parallel)=1;t1=(lower-a)./safe;t2=(upper-a)./safe;
    near=min(t1,t2);far=max(t1,t2);near(parallel)=-inf;far(parallel)=inf;
    lo=max(lo,near);hi=min(hi,far);
end
distance(possible&lo<=hi)=0;clearance=min(distance,[],2);
boxes=CM_ClosedRectangles(obstacles);
for k=1:size(boxes,1)
 inside=path(:,1)>=boxes(k,1)&path(:,1)<=boxes(k,3)&path(:,2)>=boxes(k,2)&path(:,2)<=boxes(k,4);
 clearance(inside)=0;
end
end
