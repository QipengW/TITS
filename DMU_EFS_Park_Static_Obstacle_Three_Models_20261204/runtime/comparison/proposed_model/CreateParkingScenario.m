function scenario = CreateParkingScenario(name, cfg)
%CREATEPARKINGSCENARIO  Create the parking map used by the final package.
% The parking slot is open at y=0. The bottom lane boundary is split into
% two line segments to avoid falsely closing the parking entrance.

if nargin < 1 || isempty(name)
    name = 'narrow_perpendicular';
end

slotW = 2.50;
slotL = 6.00;
laneW = 4.50;
if strcmpi(name,'wide'), laneW = 6.20; end
if strcmpi(name,'medium_perpendicular'), laneW = 5.60; end
if strcmpi(name,'tight_perpendicular'), laneW = 4.30; end
worldX = [-12, 12];
worldY = [-slotL, laneW];

scenario.name = name;
scenario.laneWidth = laneW;
scenario.slotWidth = slotW;
scenario.slotLength = slotL;
scenario.qStart = [-7.5, laneW/2, 0.0];
% Rear axle target: reverse into the slot, with the nose facing its entrance.
scenario.qGoal  = [0.0, -slotL+cfg.vehicle.LB+0.30, pi/2];
scenario.bridgeReference = [-2.2, 2.35, 0.0];
scenario.bounds = [worldX, worldY];

% Line obstacles: [x1 y1 x2 y2]
obs = [
    worldX(1), laneW, worldX(2), laneW;              % upper road boundary
    worldX(1), 0.0, -slotW/2, 0.0;                   % lower boundary, left part
     slotW/2, 0.0, worldX(2), 0.0;                   % lower boundary, right part
    -slotW/2, 0.0, -slotW/2, -slotL;                 % left slot boundary
     slotW/2, 0.0,  slotW/2, -slotL;                 % right slot boundary
    -slotW/2, -slotL, slotW/2, -slotL];              % slot rear boundary

switch lower(name)
    case {'narrow_perpendicular','tight_perpendicular','medium_perpendicular','wide'}
        % no additional obstacles
    case 'cluttered_entry'
        obs = [obs; -3.0, 0.10, -2.0, 0.10; 6.8, 0.25, 7.6, 0.45];
    case 'irregular_obstacles'
        obs = [obs; -5.2, 0.20, -4.4, 0.32; 7.2, 3.5, 8.0, 3.9];
    otherwise
        warning('Unknown scenario name. Use narrow_perpendicular instead.');
end
scenario.obstacles = obs;
scenario.description = 'Confined perpendicular parking with an open slot entrance.';
end
