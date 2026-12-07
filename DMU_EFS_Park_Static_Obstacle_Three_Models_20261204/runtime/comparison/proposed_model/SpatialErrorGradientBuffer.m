function rawPath = SpatialErrorGradientBuffer(connPath, terminalPath, cfg)
%SPATIALERRORGRADIENTBUFFER  Smoothly distribute bridge-pose mismatch.
if isempty(connPath)
    rawPath = terminalPath;
    return;
end
if isempty(terminalPath)
    rawPath = connPath;
    return;
end

PA = connPath(end,1:3);
S1 = terminalPath(1,1:3);
err = [S1(1)-PA(1), S1(2)-PA(2), WrapToPiLocal(S1(3)-PA(3))];
Nb = min(25, size(connPath,1));
for k = 1:Nb
    idx = size(connPath,1)-Nb+k;
    w = (k-1)/max(Nb-1,1);
    connPath(idx,1:2) = connPath(idx,1:2) + w*err(1:2);
    connPath(idx,3) = WrapToPiLocal(connPath(idx,3) + w*err(3));
end
rawPath = [connPath; terminalPath(2:end,:)];
% Remove near-duplicated consecutive points.
keep = true(size(rawPath,1),1);
for i = 2:size(rawPath,1)
    if hypot(rawPath(i,1)-rawPath(i-1,1), rawPath(i,2)-rawPath(i-1,2)) < 1e-4
        keep(i) = false;
    end
end
rawPath = rawPath(keep,:);
if size(rawPath,1) > 1
    for i = 1:size(rawPath,1)-1
        d = hypot(rawPath(i+1,1)-rawPath(i,1), rawPath(i+1,2)-rawPath(i,2));
        if abs(rawPath(i,4)) < 1e-8
            rawPath(i,4) = d;
        else
            rawPath(i,4) = sign(rawPath(i,4))*d;
        end
    end
    rawPath(end,4) = rawPath(end-1,4);
end
end
