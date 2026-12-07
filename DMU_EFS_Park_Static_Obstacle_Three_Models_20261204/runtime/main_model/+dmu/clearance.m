function value=clearance(q,sc,cfg)
%CLEARANCE Exact distance from a rectangle to line segments, including containment.
if isempty(sc.obstacles),value=inf;return;end
boxes=CM_ClosedRectangles(sc.obstacles);
if any(q(1)>=boxes(:,1)&q(1)<=boxes(:,3)&q(2)>=boxes(:,2)&q(2)<=boxes(:,4)),value=0;return;end
c=cos(q(3));s=sin(q(3));R=[c,-s;s,c];
a=(sc.obstacles(:,1:2)-q(1:2))*R;
b=(sc.obstacles(:,3:4)-q(1:2))*R;
v=cfg.vehicle;lo=[-v.rear,-v.width/2];hi=[v.front,v.width/2];
d=b-a;tlo=zeros(size(a,1),1);thi=ones(size(a,1),1);possible=true(size(tlo));
for dim=1:2
    parallel=abs(d(:,dim))<1e-12;
    possible=possible & ~(parallel & (a(:,dim)<lo(dim)|a(:,dim)>hi(dim)));
    den=d(:,dim);den(parallel)=1;
    ta=(lo(dim)-a(:,dim))./den;tb=(hi(dim)-a(:,dim))./den;
    low=min(ta,tb);high=max(ta,tb);low(parallel)=-inf;high(parallel)=inf;
    tlo=max(tlo,low);thi=min(thi,high);
end
if any(possible & tlo<=thi+1e-12),value=0;return;end
pts=[a;b];delta=max(max(lo-pts,pts-hi),0);
value=min(hypot(delta(:,1),delta(:,2)));
corners=[hi;hi(1),lo(2);lo;lo(1),hi(2)];
dd=sum(d.^2,2);
for i=1:4
    t=max(0,min(1,sum((corners(i,:)-a).*d,2)./max(dd,1e-20)));
    dif=corners(i,:)-(a+t.*d);
    value=min(value,min(hypot(dif(:,1),dif(:,2))));
end
end
