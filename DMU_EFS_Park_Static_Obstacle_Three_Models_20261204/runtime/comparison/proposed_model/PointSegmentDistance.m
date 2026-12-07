function d = PointSegmentDistance(p, a, b)
%POINTSEGMENTDISTANCE  Distance from point p to segment ab.
ab = b-a;
if dot(ab,ab) < 1e-12
    d = norm(p-a);
    return;
end
t = dot(p-a,ab)/dot(ab,ab);
t = max(0,min(1,t));
proj = a + t*ab;
d = norm(p-proj);
end
