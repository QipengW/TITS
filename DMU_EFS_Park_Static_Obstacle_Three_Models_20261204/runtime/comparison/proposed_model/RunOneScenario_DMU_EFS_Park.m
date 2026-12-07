function [result, efs] = RunOneScenario_DMU_EFS_Park(cfg, scenario, efs, mode)
%RUNONESCENARIO_DMU_EFS_PARK  Execute the focused DMU-EFS-Park pipeline.
% mode can be 'dmu', 'gaussian', 'density', or 'fixed'. Only 'dmu' is used by
% the final main program, while other modes are retained inside this function
% for controlled ablation without extra unused main files.

if nargin < 4
    mode = 'dmu';
end
tStart = tic;

% 1. Terminal-knowledge-guided reverse PSO.
pso = PSO_ReverseParkingInference(cfg, scenario);

% 2. Risk-aware Hybrid A* connection from start pose to bridge pose.
cfgHybrid = cfg;
cfgHybrid.hybrid.wRisk = cfg.hybrid.wRisk;
hybrid = RiskAwareHybridAStar(cfgHybrid, scenario, scenario.qStart, pso.bridgePose);

% 3. Spatial error gradient buffering and path concatenation.
rawPath = SpatialErrorGradientBuffer(hybrid.path, pso.terminalPath, cfg);

% 4. Risk feature extraction and DMU-EFS-Park parameter inference.
features = ExtractParkingRiskFeatures(rawPath, pso, hybrid, scenario, cfg);
xNorm = NormalizeRiskFeatures(features, cfg);
[params, efsInfo] = EFS_PredictParkingParams(efs, xNorm, cfg, mode);

% 5. Predictive-safety-verified dynamic safety-corridor QP.
[optPath, qp] = TrajectorySmoothing_DynamicCorridorQP(rawPath, params, scenario, cfg);

% 6. Curvature-rate constraint and minimum-jerk spatio-temporal trajectory.
[finalPath, curvInfo] = CurvatureRateLimiter(optPath, params, cfg);
trajectory = JerkLimitedVelocityProfile(finalPath, params, cfg);

% 7. Metrics and EFS rule update.
metrics = ComputePathMetrics(finalPath, scenario, cfg);
safetyAccepted = metrics.minClearance >= cfg.safe.minClearance && metrics.maxCurvatureRate <= params(6) + 1e-6;
success = hybrid.success && pso.success && safetyAccepted;
feedback.safetyAccepted = safetyAccepted;
feedback.minClearance = metrics.minClearance;
feedback.maxCurvatureRate = metrics.maxCurvatureRate;
feedback.qpFeasible = qp.feasible;
feedback.params = params;
efs = EFS_UpdateParkingRules(efs, xNorm, params, feedback, cfg, mode);

result.scenario = scenario.name;
result.success = success;
result.safetyAccepted = safetyAccepted;
result.pso = pso;
result.hybrid = hybrid;
result.efsInfo = efsInfo;
result.params = params;
result.rawPath = rawPath;
result.optPath = optPath;
result.finalPath = finalPath;
result.trajectory = trajectory;
result.qp = qp;
result.curvatureInfo = curvInfo;
result.metrics = metrics;
result.elapsedTime = toc(tStart);
end
