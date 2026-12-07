function p=rollout(q,k0,k1,distance,gear,step)
%ROLLOUT Integrate curvature linear in unsigned arc length with midpoint rule.
n=max(1,ceil(distance/step));ds=distance/n;
p=zeros(n+1,5);p(1,:)=[q,gear,k0];
for i=1:n
    ka=k0+(k1-k0)*(i-1)/n;kb=k0+(k1-k0)*i/n;
    angle=gear*.5*(ka+kb)*ds;
    mid=q(3)+angle/2;
    q=[q(1)+gear*ds*cos(mid),q(2)+gear*ds*sin(mid),dmu.wrap(q(3)+angle)];
    p(i+1,:)=[q,gear,kb];
end
end
