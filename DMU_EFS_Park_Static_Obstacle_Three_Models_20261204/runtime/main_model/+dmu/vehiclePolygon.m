function p=vehiclePolygon(q,cfg)
v=cfg.vehicle;
local=[v.front,v.width/2;v.front,-v.width/2;-v.rear,-v.width/2;-v.rear,v.width/2];
R=[cos(q(3)),-sin(q(3));sin(q(3)),cos(q(3))];
p=local*R'+q(1:2);
end
