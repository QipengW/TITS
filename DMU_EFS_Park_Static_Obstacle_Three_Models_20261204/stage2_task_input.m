function [validCfg,cfg,sc]=stage2_task_input(task,root,maps,templates)
% Instantiate frozen settings. Only seed, map/start/goal and output path vary.
if nargin<3,maps=jsondecode(fileread(fullfile(root,'protocol','Active_Maps.json')));end
if nargin<4,templates=jsondecode(fileread(fullfile(root,'protocol','Frozen_Configurations.json')));end
id=char(string(task.ID));mapid=char(string(task.Map));width=double(task.Width_m);
assert(ismember(mapid,{'S0','S1','S2','N1','N2'}),'Stage2:MapDisabled','Map not registered for this experiment');
k=find(strcmp({maps.Map},mapid)&[maps.Width_m]==width,1);assert(~isempty(k));
t=find(strcmp({templates.ID},id),1);assert(~isempty(t),'Stage2:ModelDisabled');
validCfg=restore_shape(dmu.config(),templates(t).CommonValidationCfg);
if strcmp(id,'B00'),cfg=restore_shape(dmu.config(),templates(t).ActualNativeCfg);else,cfg=restore_shape(InitParkingConfig(),templates(t).ActualNativeCfg);end
phase=char(string(task.Phase));validCfg.seed=double(task.AlgorithmSeed);validCfg.outputDir=fullfile(root,['Stage2_' upper(phase(1)) phase(2:end)]);
validCfg.search.cacheEnabled=false;
validCfg.tracking.initialError=validCfg.tracking.initialError(:)';
if isfield(cfg,'benchmark'),cfg.benchmark.seed=double(task.AlgorithmSeed);end
if strcmp(id,'B00'),cfg.seed=double(task.AlgorithmSeed);cfg.outputDir=validCfg.outputDir;end
sc=struct('name',maps(k).name,'laneWidth',width,'slotWidth',2.5,'slotLength',6, ...
 'bounds',maps(k).bounds(:)','qStart',[double(task.StartX) double(task.StartY) double(task.StartTheta)], ...
 'qGoal',[double(task.GoalX) double(task.GoalY) double(task.GoalTheta)],'obstacles',maps(k).obstacles, ...
 'mapID',mapid,'originalBoundary',maps(k).OriginalBoundary,'historicalAdded',maps(k).HistoricalAdded,'solidBoxes',maps(k).NewRectangles);
assert(validCfg.safe.clearance==.15&&validCfg.safe.planningReserve==.02&&validCfg.time.dt==.05&&validCfg.tracking.dt==.05);
assert(validCfg.vehicle.length==4.455&&validCfg.vehicle.width==1.916&&validCfg.vehicle.wheelbase==2.5);
if ~strcmp(id,'B00'),assert(cfg.vehicle.length==4.455&&cfg.vehicle.width==1.916&&cfg.vehicle.L==2.5&&abs(cfg.safe.minClearance-(validCfg.safe.clearance+validCfg.safe.planningReserve))<1e-12);end
end
function x=restore_shape(base,x)
% JSON preserves values but not 1xN versus Nx1; recover native template shapes.
if isstruct(x)&&isstruct(base)
 names=fieldnames(x);for k=1:numel(names),n=names{k};if isfield(base,n),x.(n)=restore_shape(base.(n),x.(n));end;end
elseif (isnumeric(x)||islogical(x))&&(isnumeric(base)||islogical(base))&&numel(x)==numel(base)
 x=reshape(x,size(base));
end
end
