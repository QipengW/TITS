function template=RP_ControlTemplate(reference,cfg)
% Preserve every steering/gear breakpoint of the feasible reference exactly.
% Coarse pose subsampling changes the underlying curve and is not a valid
% zero perturbation. Merge only equal-curvature runs; split long straight or
% circular runs at original vertices to retain optimization degrees of freedom.
dxy=diff(reference(:,1:2));chord=hypot(dxy(:,1),dxy(:,2));
dtheta=WrapToPiLocal(diff(reference(:,3)));moving=chord>1e-9;
assert(~any(~moving & abs(dtheta)>1e-7),'RP:InvalidReference','Stationary body rotation cannot be parameterized');
g=sign(reference(1:end-1,4));fallback=sign(sum(dxy.*[cos(reference(1:end-1,3)),sin(reference(1:end-1,3))],2));
g(g==0)=fallback(g==0);g(g==0)=1;
k=2*sin(dtheta(moving)/2)./(g(moving).*chord(moving));
arc=chord(moving);angles=dtheta(moving);turning=abs(angles)>1e-8;
arc(turning)=arc(turning).*abs(angles(turning))./(2*sin(abs(angles(turning))/2));
lengths=g(moving).*arc;controlK=[];controlLength=[];maxControlLength=.6;
for j=1:numel(k)
    merge=~isempty(controlK)&&abs(k(j)-controlK(end))<=1e-10 ...
        &&sign(lengths(j))==sign(controlLength(end)) ...
        &&abs(controlLength(end))+abs(lengths(j))<=maxControlLength+1e-10;
    if merge,controlLength(end)=controlLength(end)+lengths(j);
    else,controlK(end+1,1)=k(j);controlLength(end+1,1)=lengths(j);end %#ok<AGROW>
end
assert(~isempty(controlK),'RP:EmptyReference','No moving controls in reference');
template=struct('start',reference(1,1:3),'goal',reference(end,1:3), ...
    'kappa',controlK,'signedLengths',controlLength,'reference',reference, ...
    'dimension',2*numel(controlK),'radiusLimit',tan(cfg.vehicle.deltaMax)/cfg.vehicle.L, ...
    'maxControlLength',maxControlLength,'curvatureMergeTolerance',1e-10);
zero=RP_ControlDecode(zeros(template.dimension,1),template,.04);
template.zeroPositionError=norm(zero(end,1:2)-template.goal(1:2));
template.zeroHeadingError=abs(WrapToPiLocal(zero(end,3)-template.goal(3)));
assert(template.zeroPositionError<1e-6&&template.zeroHeadingError<1e-8, ...
    'RP:ReferenceReconstruction','Zero perturbation did not preserve the reference; source path needs a kinematic format audit');
end
