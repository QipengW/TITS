function [terminalPath, bridgePose] = SimulateReverseParkingSegment(qGoal, p, cfg)
%SIMULATEREVERSEPARKINGSEGMENT  Decode a PSO particle into a terminal path.
% A maneuver is generated backward from qGoal and then reversed into the
% executable path from the bridge pose to the target parking pose.

dStraight = p(1);
R = max(p(2), cfg.vehicle.Rmin);
arcAngle = p(3);
dTail = p(4);
steerSign = sign(p(5));
if steerSign == 0
    steerSign = -1;
end
% steerSign=-1 usually rotates heading from -pi/2 toward 0 during reverse.
delta = steerSign * atan(cfg.vehicle.L/R);
step = cfg.pso.step;

q = qGoal(:)';
pathBack = [q, 0];

n1 = max(1, ceil(dStraight/step));
for i = 1:n1
    q = VehicleKinematicStep(q, -dStraight/n1, 0, cfg.vehicle.L);
    pathBack(end+1,:) = [q, -dStraight/n1]; %#ok<AGROW>
end

arcLen = R*arcAngle;
n2 = max(1, ceil(arcLen/step));
for i = 1:n2
    q = VehicleKinematicStep(q, -arcLen/n2, delta, cfg.vehicle.L);
    pathBack(end+1,:) = [q, -arcLen/n2]; %#ok<AGROW>
end

if dTail > 1e-6
    n3 = max(1, ceil(dTail/step));
    for i = 1:n3
        q = VehicleKinematicStep(q, -dTail/n3, 0, cfg.vehicle.L);
        pathBack(end+1,:) = [q, -dTail/n3]; %#ok<AGROW>
    end
end

bridgePose = pathBack(end,1:3);
terminalPath = flipud(pathBack);
% Direction signs are used only for gear-switch counting and plotting.
for i = 1:size(terminalPath,1)-1
    ds = hypot(terminalPath(i+1,1)-terminalPath(i,1), terminalPath(i+1,2)-terminalPath(i,2));
    terminalPath(i,4) = -ds;
end
if size(terminalPath,1) > 1
    terminalPath(end,4) = terminalPath(end-1,4);
end
end
