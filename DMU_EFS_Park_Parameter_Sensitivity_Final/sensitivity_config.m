function [cfg,p,scan]=sensitivity_config()
% Latest executed comparison protocol; no physical settings are retuned.
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'main_model'),'-begin');addpath(fullfile(root,'helpers'));
p=experiment_protocol('preexperiment');cfg=dmu.config();
cfg.search.cacheEnabled=false;cfg.search.maxSeconds=p.nativeBudgetSeconds*.4;
cfg.safe.clearance=p.physicalClearance;cfg.safe.planningReserve=p.planningReserve;
cfg.tracking.enforceSpatialRate=p.enforceActualSpatialRate;cfg.tracking.initialError=p.trackingInitialError;
cfg.time.dt=p.timeStep;cfg.tracking.dt=p.timeStep;
scan=jsondecode(fileread(fullfile(root,'parameter_scan.json')));
end
