function dmin = ComputeVehicleClearance(q, obstacles, cfg)
%COMPUTEVEHICLECLEARANCE  Minimum distance between vehicle polygon and line obstacles.
poly = VehiclePolygon(q, cfg);
boxes=CM_ClosedRectangles(obstacles);
if any(q(1)>=boxes(:,1)&q(1)<=boxes(:,3)&q(2)>=boxes(:,2)&q(2)<=boxes(:,4)),dmin=0;return;end
dmin = inf;
for j = 1:size(obstacles,1)
    a = obstacles(j,1:2);
    b = obstacles(j,3:4);
    % An obstacle segment can lie wholly inside the body without crossing an
    % edge. The previous edge-distance checks missed that collision.
    if inpolygon(a(1),a(2),poly(:,1),poly(:,2)) || ...
            inpolygon(b(1),b(2),poly(:,1),poly(:,2))
        dmin = 0;
        return;
    end
    % Vertex-to-obstacle distances.
    for i = 1:size(poly,1)
        dmin = min(dmin, PointSegmentDistance(poly(i,:), a, b));
    end
    % Obstacle endpoints to vehicle edges and edge intersection.
    for i = 1:size(poly,1)
        c = poly(i,:);
        d = poly(mod(i,size(poly,1))+1,:);
        if SegmentsIntersect(a,b,c,d)
            dmin = 0;
            return;
        end
        dmin = min(dmin, PointSegmentDistance(a, c, d));
        dmin = min(dmin, PointSegmentDistance(b, c, d));
    end
end
end
