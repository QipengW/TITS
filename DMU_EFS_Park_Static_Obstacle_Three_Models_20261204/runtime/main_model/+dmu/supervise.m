function [params, info] = supervise(params, path, scenario, cfg, enabled)
%SUPERVISE Four-side obstacle field and bounded one-sided parameter correction.
% Phi_c=mean_i(exp(-d_c,i/(d0+eps))), c=front,left,right,rear. Distances
% are actual Euclidean distances from each oriented body edge to obstacle
% segments. Final acceptance still requires the caller's dmu.validate gate.
if nargin<5, enabled=true; end
o=dmu.efsOptions(cfg);
[params,policy]=dmu.efsParameterPolicy(params,cfg,0);
info.enabled=logical(enabled); info.before=params; info.policy=policy;
info.directionOrder={'front','left','right','rear'};
info.directionalClearance=zeros(0,4); info.samplePressures=zeros(0,4);
info.pressures=zeros(1,4);
info.Phi=struct('front',0,'left',0,'right',0,'rear',0);
info.directionalPressure=0; info.proximityPressure=0; info.asymmetry=0;
info.pressureVector=[0 0]; info.validationRequired=true;
info.isSafetyCertificate=false; info.applied=false; info.correctiveStrength=0;
info.directionalField=zeros(size(path,1),2);
info.lateralBias=zeros(size(path,1),1);
info.sampleClearance=[]; info.sampleIndices=[];
info.riskDistance=o.riskDistance;
if ~enabled || isempty(path) || size(path,2)<3
    info.after=params; return;
end
n=size(path,1); ids=unique(round(linspace(1,n,min(80,n))));
distance=inf(numel(ids),4); field=zeros(numel(ids),2); lateral=zeros(numel(ids),1);
clearance=zeros(numel(ids),1);
for j=1:numel(ids)
    q=path(ids(j),1:3);
    body=dmu.vehiclePolygon(q,cfg);
    % Vehicle polygon order: front-left, front-right, rear-right, rear-left.
    edges=[1 2;4 1;2 3;3 4];
    for side=1:4
        distance(j,side)=localEdgeClearance(body(edges(side,1),:), ...
            body(edges(side,2),:),scenario.obstacles);
    end
    clearance(j)=dmu.clearance(q,scenario,cfg);
end
samplePhi=exp(-max(distance,0)/(o.riskDistance+eps));
Phi=mean(samplePhi,1); PhiMax=max(Phi); PhiLat=abs(Phi(2)-Phi(3));
for j=1:numel(ids)
    theta=path(ids(j),3);
    longitudinal=samplePhi(j,4)-samplePhi(j,1);
    transverse=samplePhi(j,3)-samplePhi(j,2);
    field(j,:)=[cos(theta),sin(theta)]*longitudinal+ ...
        [-sin(theta),cos(theta)]*transverse;
    lateral(j)=o.directionProbe*tanh(transverse);
end
if numel(ids)>1
    info.directionalField=interp1(ids(:),field,(1:n)','linear');
    info.lateralBias=interp1(ids(:),lateral,(1:n)','linear');
else
    info.directionalField=field; info.lateralBias=lateral;
end
info.directionalClearance=distance;
info.samplePressures=samplePhi; info.pressures=Phi;
info.Phi=struct('front',Phi(1),'left',Phi(2),'right',Phi(3),'rear',Phi(4));
info.directionalPressure=PhiMax; info.proximityPressure=PhiMax;
info.asymmetry=PhiLat; info.pressureVector=mean(field,1);
info.sampleClearance=clearance; info.sampleIndices=ids;
% The public supervisor gain scales all correction gains in sensitivity runs.
g=o.directionGain;
info.gains=struct('risk',g*o.lambdaRisk,'margin',g*o.lambdaMargin, ...
    'lateral',g*o.lambdaLateral,'eta',g*o.lambdaEta,'velocity',g*o.lambdaVelocity);
params.wRisk=params.wRisk*(1+info.gains.risk*PhiMax);
params.bSafe=params.bSafe+info.gains.margin*PhiMax+info.gains.lateral*PhiLat;
params.etaMax=params.etaMax*(1-info.gains.eta*PhiMax);
params.vMax=params.vMax*(1-info.gains.velocity*PhiMax);
[params,info.policy]=dmu.efsParameterPolicy(params,cfg,0);
info.correctiveStrength=g*PhiMax;
info.applied=info.correctiveStrength>0; info.after=params;
info.pressureDefinition='mean(exp(-body-edge-to-obstacle distance/(d0+eps)))';
end

function value=localEdgeClearance(a,b,obstacles)
% Exact segment-to-segment distance, including crossings and collinear overlap.
if isempty(obstacles), value=inf; return; end
c=obstacles(:,1:2); d=obstacles(:,3:4); v=d-c; u=b-a; w=c-a;
den=u(1)*v(:,2)-u(2)*v(:,1);
nonparallel=abs(den)>1e-12;
safeDen=den; safeDen(~nonparallel)=1;
t=(w(:,1).*v(:,2)-w(:,2).*v(:,1))./safeDen;
s=(w(:,1)*u(2)-w(:,2)*u(1))./safeDen;
crossed=nonparallel & t>=-1e-12 & t<=1+1e-12 & s>=-1e-12 & s<=1+1e-12;
u2=max(sum(u.^2),1e-20);
collinear=~nonparallel & abs(w(:,1)*u(2)-w(:,2)*u(1))<1e-12;
ta=sum((c-a).*u,2)/u2; tb=sum((d-a).*u,2)/u2;
overlap=collinear & max(ta,tb)>=-1e-12 & min(ta,tb)<=1+1e-12;
if any(crossed|overlap), value=0; return; end
tc=min(max(ta,0),1); td=min(max(tb,0),1);
dc=c-(a+tc.*u); dd=d-(a+td.*u);
v2=max(sum(v.^2,2),1e-20);
sa=min(max(sum((a-c).*v,2)./v2,0),1);
sb=min(max(sum((b-c).*v,2)./v2,0),1);
da=a-(c+sa.*v); db=b-(c+sb.*v);
value=min([sqrt(sum(dc.^2,2));sqrt(sum(dd.^2,2)); ...
    sqrt(sum(da.^2,2));sqrt(sum(db.^2,2))]);
end
