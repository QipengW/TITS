%% main_DMU_EFS_Park
% Final focused MATLAB package for the T-ITS manuscript:
% DMU-EFS-Park: density-membership-utility driven EFS for automated parking.
% Only the main program and actually called subfunctions are included.
clear; clc; close all;

cfg = InitParkingConfig();
scenario = CreateParkingScenario('narrow_perpendicular', cfg);
efs = EFS_InitParkingRules(cfg);

[result, efs] = RunOneScenario_DMU_EFS_Park(cfg, scenario, efs, 'dmu');
PlotParkingResult(result, scenario, cfg);

fprintf('\n========== DMU-EFS-Park final result ==========\n');
fprintf('Planner success       : %d\n', result.success);
fprintf('Safety accepted       : %d\n', result.safetyAccepted);
fprintf('Path length           : %.3f m\n', result.metrics.pathLength);
fprintf('Minimum clearance     : %.3f m\n', result.metrics.minClearance);
fprintf('Maximum curvature     : %.4f 1/m\n', result.metrics.maxCurvature);
fprintf('Maximum curvature rate: %.4f 1/m^2\n', result.metrics.maxCurvatureRate);
fprintf('Gear switches         : %d\n', result.metrics.gearSwitches);
fprintf('Expanded nodes        : %d\n', result.hybrid.expandedNodes);
fprintf('QP trials             : %d\n', result.qp.trials);
fprintf('Active EFS rules      : %d\n', numel(efs.rules));
fprintf('Elapsed time          : %.3f s\n', result.elapsedTime);
fprintf('==============================================\n');

% Output a tracking-ready reference for Simulink or a low-level controller.
% Columns: [t, x, y, theta, v, kappa, a]
Simulink_Trajectory = result.trajectory;
assignin('base','Simulink_Trajectory',Simulink_Trajectory);
