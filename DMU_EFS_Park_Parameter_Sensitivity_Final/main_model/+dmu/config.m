function cfg = config()
%CONFIG Reproducible physical limits and numerical settings (SI units).
cfg.version = '2026.10.06'; cfg.seed = 2;
cfg.vehicle.wheelbase = 2.5; cfg.vehicle.front = 3.44;
cfg.vehicle.rear = 1.015; cfg.vehicle.width = 1.916;
cfg.vehicle.length = cfg.vehicle.front+cfg.vehicle.rear;
cfg.vehicle.maxSteer = 35*pi/180;
cfg.limits.maxCurvature = tan(cfg.vehicle.maxSteer)/cfg.vehicle.wheelbase;
cfg.limits.maxCurvatureRate = 0.80;
cfg.limits.maxSpeed = 1; cfg.limits.maxAccel = 0.6;
cfg.limits.maxJerk = 1; cfg.limits.maxSteerRate = 0.6;
cfg.safe.clearance = 0.15;
cfg.validation.positionTol = 0.04; cfg.validation.headingTol = pi/180;
cfg.validation.sampleStep = 0.04; cfg.validation.kinematicTol = 0.03;
cfg.search.maxNodes = 16000; cfg.search.step = 0.25;
cfg.search.xyResolution = 0.08; cfg.search.thetaResolution = 2*pi/180;
cfg.search.sampleStep = 0.07; cfg.search.analyticDistance = 8;
cfg.search.heuristicWeight = 1.15; cfg.search.riskWeight = 2;
cfg.search.reversePenalty = 1.1; cfg.search.gearPenalty = 2.0;
cfg.search.maxSeconds = 60;
cfg.search.cacheEnabled = true;
cfg.pso.numParticles = 12; cfg.pso.maxIter = 8;
cfg.pso.inertia = .65; cfg.pso.cognitive = 1.4; cfg.pso.social = 1.4;
cfg.pso.bounds = [2.7,4.8;1/cfg.limits.maxCurvature,5.2;0,1.0];
cfg.pso.sampleStep = .09;
cfg.efs.temperature = .8; cfg.efs.membershipNew = .18;
cfg.efs.noveltyNew = .55; cfg.efs.maxRules = 16;
cfg.supervisor.gain = .6;
cfg.qp.maxTrials = 3; cfg.qp.dynamicCorridor = true; cfg.qp.fixedWidth=.12;
cfg.qp.maxPoints = 100; cfg.qp.minWidth = .015; cfg.qp.maxWidth = .25;
cfg.time.dt = .05;
cfg.tracking.dt = .05; cfg.tracking.lookahead = .7;
cfg.tracking.maxTimeFactor = 2;
cfg.outputDir = fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
end
