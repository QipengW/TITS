function path=RP_ControlDecode(z,template,spacing)
% Integrate an arbitrary signed, piecewise-curvature maneuver sequence.
if nargin<3,spacing=.04;end
n=numel(template.kappa);z=z(:);assert(numel(z)==2*n);
kappa=max(-template.radiusLimit,min(template.radiusLimit,template.kappa+.60*z(1:n)));
lengths=template.signedLengths+1.0*z(n+1:end);
pose=template.start;path=[pose,sign(lengths(1))];
if path(1,4)==0,path(1,4)=1;end
for k=1:n
    if abs(lengths(k))<1e-8,continue;end
    count=max(1,ceil(abs(lengths(k))/spacing));h=lengths(k)/count;g=sign(h);path(end,4)=g;
    for j=1:count
        angle=pose(3)+h*kappa(k);
        if abs(kappa(k))<1e-10,xy=pose(1:2)+h*[cos(pose(3)),sin(pose(3))];
        else,xy=pose(1:2)+[(sin(angle)-sin(pose(3)))/kappa(k),(-cos(angle)+cos(pose(3)))/kappa(k)];end
        pose=[xy,WrapToPiLocal(angle)];path(end+1,:)=[pose,g]; %#ok<AGROW>
    end
end
end
