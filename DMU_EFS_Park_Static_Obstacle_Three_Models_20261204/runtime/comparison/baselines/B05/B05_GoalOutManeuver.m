function path=B05_GoalOutManeuver(z,scenario,cfg,ds)
%B05_GOALOUTMANEUVER Ten-variable, curvature-rate-bounded CMA decoder.
% Coordinate 1 adjusts the overall turning radius; coordinates 2:10
% smoothly redistribute curvature. Integration uses heading at each step's
% midpoint. The constructed forward exit is reversed for parking.
if nargin<4,ds=0.10;end
z=z(:);if numel(z)~=10,error('Expected ten curvature variables.');end
peak=min(0.274,1/cfg.vehicle.Rmin-0.006)+0.004*z(1);
peak=max(0.260,min(1/cfg.vehicle.Rmin-0.002,peak));
uKnots=linspace(0,1,11)';values=[0;z(2:10);0];
L=pi/(2*peak)+peak/0.7;
for pass=1:2
    narc=max(2,ceil(L/ds));u=((1:narc)'-0.5)/narc;
    envelope=min([ones(narc,1),u/0.064,(1-u)/0.064],[],2);
    shape=interp1(uKnots,values,u,'pchip');
    kap=envelope.*(peak+0.0025*shape);
    kap=max(0,min(1/cfg.vehicle.Rmin-0.001,kap));
    L=(pi/2)/mean(kap);
end
% A final normalization removes tiny quadrature drift in the end heading.
h=L/narc;kap=kap*(pi/2)/sum(kap*h);
q=[0 0 pi/2];arc=zeros(narc+1,3);arc(1,:)=q;
for j=1:narc
    dth=-h*kap(j);mid=q(3)+dth/2;
    factor=1;if abs(dth)>1e-10,factor=sin(dth/2)/(dth/2);end
    q=[q(1:2)+h*factor*[cos(mid),sin(mid)],q(3)+dth];
    arc(j+1,:)=q;
end
straight=scenario.qStart(2)-scenario.qGoal(2)-arc(end,2);
if straight<=0,path=[];return;end
ns=max(1,ceil(straight/ds));hs=straight/ns;
q=scenario.qGoal;exit=zeros(ns+narc+1,3);exit(1,:)=q;
for j=1:ns
    q=[q(1:2)+hs*[cos(q(3)),sin(q(3))],q(3)];
    exit(j+1,:)=q;
end
for j=2:narc+1
    exit(ns+j,1:2)=q(1:2)+arc(j,1:2)-arc(1,1:2);
    exit(ns+j,3)=arc(j,3);
end
bridge=exit(end,:);reverse=[flipud(exit),-ones(size(exit,1),1)];
approach=bridge(1)-scenario.qStart(1);
if approach<=0,path=[];return;end
na=max(1,ceil(approach/ds));
front=[linspace(scenario.qStart(1),bridge(1),na+1)', ...
    repmat(scenario.qStart(2),na+1,1),zeros(na+1,1),ones(na+1,1)];
path=[front(1:end-1,:);reverse];
path(1,1:3)=scenario.qStart;path(end,1:3)=scenario.qGoal;
end
