function flag = SegmentsIntersect(p1,p2,q1,q2)
%SEGMENTSINTERSECT  Robust 2-D segment intersection test.
flag = false;
o1 = orient(p1,p2,q1);
o2 = orient(p1,p2,q2);
o3 = orient(q1,q2,p1);
o4 = orient(q1,q2,p2);
if o1*o2 < 0 && o3*o4 < 0
    flag = true; return;
end
if abs(o1) < 1e-10 && onseg(p1,q1,p2), flag = true; return; end
if abs(o2) < 1e-10 && onseg(p1,q2,p2), flag = true; return; end
if abs(o3) < 1e-10 && onseg(q1,p1,q2), flag = true; return; end
if abs(o4) < 1e-10 && onseg(q1,p2,q2), flag = true; return; end
end

function v = orient(a,b,c)
v = (b(1)-a(1))*(c(2)-a(2)) - (b(2)-a(2))*(c(1)-a(1));
end

function tf = onseg(a,b,c)
tf = b(1) >= min(a(1),c(1))-1e-10 && b(1) <= max(a(1),c(1))+1e-10 && ...
     b(2) >= min(a(2),c(2))-1e-10 && b(2) <= max(a(2),c(2))+1e-10;
end
