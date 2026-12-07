function path = ReconstructPath(nodes, idx)
%RECONSTRUCTPATH  Reconstruct path from a node list.
rows = [];
while idx > 0
    rows = [nodes(idx).q, nodes(idx).D; rows]; %#ok<AGROW>
    idx = nodes(idx).parent;
end
path = rows;
if size(path,1) > 1
    for i = 1:size(path,1)-1
        if abs(path(i,4)) < 1e-9
            path(i,4) = hypot(path(i+1,1)-path(i,1), path(i+1,2)-path(i,2));
        end
    end
    path(end,4) = path(end-1,4);
end
end
