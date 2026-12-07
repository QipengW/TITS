function audit=CM_AuditCandidate(path,scenario,validatedCfg)
%CM_AUDITCANDIDATE Check a local Nx4 path with the rebuilt model's validator.
% The fourth input column is the local signed step, not physical curvature.
% Segment curvature is inferred from geometry; this does not improve the path.
audit=struct('finitePath',false,'certifiedClearance',false, ...
    'endpointOK',false,'kinematicsOK',false,'curvatureOK',false, ...
    'curvatureRateOK',false,'planningAccepted',false, ...
    'strictAccepted',false,'minClearance',NaN, ...
    'clearanceLowerBound',NaN,'pathLength',NaN, ...
    'maxCurvature',NaN,'maxCurvatureRate',NaN, ...
    'endpointError',NaN,'headingError',NaN,'reasons','');
if ~isnumeric(path)||size(path,2)<4||size(path,1)<2||~all(isfinite(path(:)))
    audit.reasons='Invalid finite Nx4 path';return
end
audit.finitePath=true;
n=size(path,1); dp=diff(path(:,1:2)); ds=hypot(dp(:,1),dp(:,2));
dtheta=atan2(sin(diff(path(:,3))),cos(diff(path(:,3))));
gear=sign(path(:,4));
for i=1:n
    if gear(i)==0
        if i>1,gear(i)=gear(i-1);else,gear(i)=1;end
    end
end
% Store each segment's geometric body curvature at its source vertex.
kappa=zeros(n,1);
active=ds>1e-9;
kappa(1:n-1)=0;
kappa(find(active))=2*sin(dtheta(active)/2)./(gear(find(active)).*ds(active)); %#ok<FNDSB>
if n>1,kappa(n)=kappa(n-1);end
physical=[path(:,1:3),gear,kappa];
if size(path,2)>=5,physical(:,5)=path(:,5);end
try
    [accepted,detail]=dmu.validate(physical,scenario,validatedCfg);
    m=detail.metrics;
catch ME
    audit.reasons=['Validator error: ' ME.message];return
end
audit.minClearance=m.minClearance;
audit.clearanceLowerBound=m.clearanceLowerBound;
audit.pathLength=m.pathLength;
audit.maxCurvature=m.maxCurvature;
audit.maxCurvatureRate=m.maxCurvatureRate;
audit.endpointError=m.terminalPositionError;
audit.headingError=m.terminalHeadingError;
audit.certifiedClearance=detail.collisionFree;
audit.endpointOK=detail.endpointsOK;
audit.kinematicsOK=detail.kinematicsOK;
audit.curvatureOK=detail.curvatureOK;
audit.curvatureRateOK=detail.curvatureRateOK;
audit.planningAccepted=detail.collisionFree&&detail.endpointsOK&&detail.boundsOK&& ...
    detail.geometricCurvatureOK&&m.maxKinematicResidual<=validatedCfg.validation.kinematicTol;
audit.strictAccepted=accepted;
audit.reasons=strjoin(detail.reasons,', ');
end
