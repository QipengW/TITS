function [J,V,path]=RP_ControlFitness(z,template,sc,cfg,offsets,mode)
if nargin<5,offsets=[0 0];end
if nargin<6,mode='worst';end
% Use the same resolution as the accepted native candidate. A coarse .12 m
% grid can reward an optimizer for collisions hidden between fitness nodes.
path=RP_ControlDecode(z,template,.04);clearances=zeros(size(offsets,1),1);
for j=1:size(offsets,1)
    shifted=sc;shifted.obstacles=sc.obstacles+repmat(offsets(j,:),size(sc.obstacles,1),2);
    clearances(j)=min(CM_ClearanceProfile(path,shifted,cfg));
end
if strcmp(mode,'chance')
    collisionViolation=max(0,mean(clearances<cfg.safe.minClearance)-.05)+mean(max(0,cfg.safe.minClearance-clearances));
else,collisionViolation=max(0,cfg.safe.minClearance-min(clearances));end
b=sc.bounds;boundViolation=max([0;b(1)-path(:,1);path(:,1)-b(2);b(3)-path(:,2);path(:,2)-b(4)]);
position=norm(path(end,1:2)-sc.qGoal(1:2));heading=abs(WrapToPiLocal(path(end,3)-sc.qGoal(3)));
V=collisionViolation+max(0,position-.04)+max(0,heading-pi/180)+boundViolation;
% SF's numerical feasibility tolerance must not reclassify a strictly
% positive safety deficit as feasible. Preserve the ordering of deficits.
if V>0,V=V+1e-6;end
length=sum(hypot(diff(path(:,1)),diff(path(:,2))));gears=sum(diff(sign(path(:,4)))~=0);
n=numel(template.kappa);kappa=max(-template.radiusLimit,min(template.radiusLimit,template.kappa+.60*z(1:n)));
J=length/.7+2*gears+.05*sum(diff(kappa).^2)+.001*sum(z.^2);
end
