function a = efsActivation(efs, x, cfg)
%EFSACTIVATION Gaussian membership, local density and streaming typicality.
o=dmu.efsOptions(cfg);
assert(numel(x)==8 && all(isfinite(x(:))),'dmu:EFSInput','EFS input must be eight finite values.');
x=reshape(x,1,8); L=numel(efs.rules);
psi=zeros(1,L); density=zeros(1,L); distance=zeros(1,L);
for j=1:L
    d=x-efs.rules(j).center;
    C=(efs.rules(j).cov+efs.rules(j).cov')/2+o.covarianceFloor*eye(8);
    maha=max(0,d*(C\d'));
    psi(j)=exp(-0.5*min(maha,1400));
    distance(j)=sum(d.^2);
    density(j)=1/(1+distance(j)/(8*o.covariance));
end
[a.bestMembership,a.bestIndex]=max(psi);
a.localNovelty=1-exp(-min(distance)/(2*o.covariance));
if efs.streamCount>2
    variance=max(efs.streamM2/max(efs.streamCount-1,1),o.covarianceFloor);
    a.streamDensity=1/(1+mean((x-efs.streamMean).^2./variance));
else
    a.streamDensity=1;
end
a.streamNovelty=1-a.streamDensity;
a.novelty=0.75*a.localNovelty+0.25*a.streamNovelty;
if sum(psi)>realmin
    a.membershipWeights=psi/sum(psi);
else
    a.membershipWeights=zeros(1,L); a.membershipWeights(a.bestIndex)=1;
end
a.densityWeights=density/sum(density);
a.membership=psi; a.localDensity=density; a.distanceSquared=distance;
end
