function cfg = InitParkingConfig()
%INITPARKINGCONFIG  Vehicle, planner, optimizer, and DMU-EFS-Park settings.

% Vehicle geometry. Rear axle center is used as the reference point.
cfg.vehicle.length = 4.455;
cfg.vehicle.width  = 1.916;
cfg.vehicle.L      = 2.500;
cfg.vehicle.LF     = 0.940;
cfg.vehicle.LB     = 1.015;
cfg.vehicle.deltaMax = deg2rad(35);
cfg.vehicle.Rmin = cfg.vehicle.L / tan(cfg.vehicle.deltaMax);

% Safety parameters.
cfg.safe.minClearance = 0.15;
cfg.safe.riskDistance = 0.80;

% Reverse PSO terminal inference.
cfg.pso.numParticles = 70;
cfg.pso.maxIter = 70;
cfg.pso.w = 0.72;
cfg.pso.c1 = 1.45;
cfg.pso.c2 = 1.45;
cfg.pso.step = 0.20;
cfg.pso.bounds = [ ...
    1.2, 4.2;    % straight reverse distance from target
    3.7, 7.5;    % turning radius
    0.35, 1.45;  % arc angle
    0.0, 2.2;    % final short reverse distance
   -1.0, 1.0];   % steering sign variable

% Risk-aware Hybrid A* connection.
cfg.hybrid.xyResolution = 0.35;
cfg.hybrid.thetaResolution = deg2rad(15);
cfg.hybrid.step = 0.45;
cfg.hybrid.maxIter = 8000;
cfg.hybrid.goalTol = 0.70;
cfg.hybrid.headingTol = deg2rad(38);
cfg.hybrid.steerSamples = [-cfg.vehicle.deltaMax, -0.5*cfg.vehicle.deltaMax, 0, 0.5*cfg.vehicle.deltaMax, cfg.vehicle.deltaMax];
cfg.hybrid.dirSamples = [1, -1];
cfg.hybrid.wDist  = 1.0;
cfg.hybrid.wSteer = 0.08;
cfg.hybrid.wGear  = 0.35;
cfg.hybrid.wRisk  = 2.0;
cfg.hybrid.wHeur  = 1.15;

% DMU-EFS-Park feature normalization bounds.
% Features: [dmin, dmean, kappaMax, etaMax, Ngear, eBridge, Wlane, Nexp]
cfg.efs.featureMin = [0.00, 0.00, 0.00, 0.00, 0, 0.0, 4.2, 0];
cfg.efs.featureMax = [1.50, 2.50, 0.55, 1.20, 6, 2.5, 6.5, 4000];
cfg.efs.eps = 1e-8;
cfg.efs.membershipNew = 0.18;
cfg.efs.noveltyNew = 0.55;
cfg.efs.pruneActivation = 0.03;
cfg.efs.pruneUtility = -0.20;
cfg.efs.maxRules = 12;
cfg.efs.cov0 = 0.10;
cfg.efs.covMin = 0.015;
cfg.efs.learningRate = 0.12;

% Adaptive parameter vector:
% [wRisk, wRef, wSmooth, wJerk, bSafe, etaMax, kappaMax, vMax, bridgeRadius]
cfg.param.default = [2.0, 90, 350, 2500, 0.18, 0.55, 0.28, 1.00, 0.70];
cfg.param.min     = [0.5, 20,  50,  300, 0.12, 0.20, 0.18, 0.35, 0.30];
cfg.param.max     = [6.0, 250, 1500, 9000, 0.35, 0.90, 0.35, 1.50, 1.20];

% QP / safety-corridor optimization.
cfg.qp.maxTrials = 4;
cfg.qp.gamma = 0.65;
cfg.qp.bMin = 0.05;
cfg.qp.bMax = 0.55;
cfg.qp.numInterp = 160;

% Executable trajectory generation.
cfg.traj.ds = 0.08;
cfg.traj.totalTime = 18.0;
cfg.traj.dt = 0.05;

% Plotting.
cfg.plot.vehicleEvery = 18;
end
