function [result,efs,cfg,scenario]=main_DMU_EFS_Park(options)
%MAIN_DMU_EFS_PARK Run the complete default experiment and export evidence.
% Run: [result,efs,cfg,scenario]=main_DMU_EFS_Park;
if nargin<1,options=struct();end
cfg=dmu.config();scenario=dmu.scenario('narrow_perpendicular',cfg);
if isfield(options,'cfg'),cfg=options.cfg;scenario=dmu.scenario('narrow_perpendicular',cfg);end
if isfield(options,'scenario'),scenario=options.scenario;end
fprintf('DMU-EFS-Park | seed %d | lane %.2f m | slot %.2f x %.2f m\n', ...
    cfg.seed,scenario.laneWidth,scenario.slotWidth,scenario.slotLength);
[result,efs]=dmu.run(cfg,scenario,[],options);
if ~isfolder(cfg.outputDir),mkdir(cfg.outputDir);end
save(fullfile(cfg.outputDir,'main_result.mat'),'result','efs','cfg','scenario');
if ~isempty(result.finalPath)
    writematrix(result.finalPath,fullfile(cfg.outputDir,'path_xy_heading_gear_curvature.csv'));
    if isfield(result.trajectory,'samples')
        writetable(array2table(result.trajectory.samples,'VariableNames',result.trajectory.columns), ...
            fullfile(cfg.outputDir,'reference_trajectory.csv'));
    end
    fig=dmu.plotResult(result,scenario,cfg);
    exportgraphics(fig,fullfile(cfg.outputDir,'main_result.png'),'Resolution',140);
end
fprintf('Planning=%d | safety=%d | executable=%d | tracking=%d\n', ...
    result.planningSuccess,result.safetyAccepted,result.success,result.trackingSuccess);
fprintf('Clearance %.4f m | length %.3f m | shifts %g | time %.2f s\n', ...
    result.metrics.minClearance,result.metrics.pathLength,result.metrics.gearSwitches,result.elapsedTime);
if ~result.success,fprintf('Failure: %s\n',result.failureReason);end
end
