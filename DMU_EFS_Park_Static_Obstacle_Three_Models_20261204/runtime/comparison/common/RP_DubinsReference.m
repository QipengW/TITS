function [checked,geometric,info]=RP_DubinsReference(start,goal,sc,cfg)
% Forward-only kinematic initialization; never overwrite an initial heading.
checked=[];geometric=[];info=struct('tested',0,'collisionFree',false);
connection=dubinsConnection('MinTurningRadius',cfg.vehicle.Rmin+1e-4);
[segments,cost]=connect(connection,start,goal,'PathSegments','all');[~,order]=sort(cost);
for candidateIndex=order(:)'
    segment=segments{candidateIndex};if ~isfinite(segment.Length),continue;end
    locations=unique([0:.04:segment.Length,segment.Length,cumsum(abs(segment.MotionLengths))]);locations=locations(locations<=segment.Length+1e-8);
    pose=interpolate(segment,locations);candidate=[pose,ones(size(pose,1),1)];info.tested=info.tested+1;
    if isempty(geometric),geometric=candidate;end
    b=sc.bounds;inside=all(pose(:,1)>=b(1)&pose(:,1)<=b(2)&pose(:,2)>=b(3)&pose(:,2)<=b(4));
    if inside&&all(CM_ClearanceProfile(candidate,sc,cfg)>=cfg.safe.minClearance)
        checked=candidate;info.collisionFree=true;break;
    end
end
end
