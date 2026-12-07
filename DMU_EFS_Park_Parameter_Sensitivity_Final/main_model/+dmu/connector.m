function path=connector(q0,k0,q1,k1,gear,sc,cfg,params)
%CONNECTOR G2 quintic Hermite connection, accepted only after physical checks.
path=[];dist=norm(q1(1:2)-q0(1:2));
if dist<1e-6
    if abs(dmu.wrap(q1(3)-q0(3)))<1e-6,path=[q0,gear,k0];end
    return;
end
for scale=[1,1.3,.75,1.7]
    ell=dist*scale;t0=gear*[cos(q0(3)),sin(q0(3))];t1=gear*[cos(q1(3)),sin(q1(3))];
    v0=ell*t0;v1=ell*t1;
    a0=gear*k0*ell^2*[-t0(2),t0(1)];a1=gear*k1*ell^2*[-t1(2),t1(1)];
    c0=q0(1:2);c1=v0;c2=a0/2;
    rhs=[q1(1:2)-c0-c1-c2;v1-c1-2*c2;a1-2*c2];
    tail=[1,1,1;3,4,5;6,12,20]\rhs;
    c=[c0;c1;c2;tail];n=max(20,ceil(dist*scale/cfg.validation.sampleStep));u=linspace(0,1,n+1)';
    xy=[ones(size(u)),u,u.^2,u.^3,u.^4,u.^5]*c;
    vel=[ones(size(u)),2*u,3*u.^2,4*u.^3,5*u.^4]*c(2:6,:);
    acc=[2*ones(size(u)),6*u,12*u.^2,20*u.^3]*c(3:6,:);
    mag=hypot(vel(:,1),vel(:,2));if min(mag)<.1*dist,continue;end
    kap=gear*(vel(:,1).*acc(:,2)-vel(:,2).*acc(:,1))./mag.^3;
    ds=hypot(diff(xy(:,1)),diff(xy(:,2)));
    if max(abs(kap))>params.kappaMax+1e-6||max(abs(diff(kap))./max(ds,1e-10))>params.etaMax+1e-6,continue;end
    th=dmu.wrap(atan2(vel(:,2),vel(:,1))+(gear<0)*pi);
    test=[xy,th,gear*ones(size(u)),kap];
    safe=true;
    for j=1:size(test,1)
        if dmu.clearance(test(j,1:3),sc,cfg)<cfg.safe.clearance,safe=false;break;end
    end
    if safe,path=test;return;end
end
end
