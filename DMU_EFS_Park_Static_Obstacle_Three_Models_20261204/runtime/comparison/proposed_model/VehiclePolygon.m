function poly = VehiclePolygon(q, cfg)
%VEHICLEPOLYGON  8-keypoint vehicle polygon in world coordinates.
L = cfg.vehicle.L; LF = cfg.vehicle.LF; LB = cfg.vehicle.LB; W = cfg.vehicle.width;
local = [
    L+LF,  W/2;
    L+LF, -W/2;
    (L+LF)/2, -W/2;
    0, -W/2;
    -LB, -W/2;
    -LB,  W/2;
    0,  W/2;
    (L+LF)/2,  W/2];
R = [cos(q(3)),-sin(q(3)); sin(q(3)),cos(q(3))];
poly = (R*local')' + q(1:2);
end
