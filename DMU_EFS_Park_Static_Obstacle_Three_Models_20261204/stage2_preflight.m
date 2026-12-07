function report=stage2_preflight(phase)
% Read-only input/configuration checks. Never dispatches a native planner.
if nargin<1,phase='pilot';end
root=fileparts(mfilename('fullpath'));assert(ismember(phase,{'pilot','formal'}));
addpath(fullfile(root,'runtime','comparison'),'-begin');setup_paths();addpath(fullfile(root,'runtime','main_model'),'-begin');
freeze=jsondecode(fileread(fullfile(root,'protocol','Runtime_Source_Freeze.json')));
for k=1:numel(freeze),assert(strcmp(stage2_sha256(fullfile(root,freeze(k).File)),freeze(k).SHA256),'Stage2:SourceChanged','Frozen native source changed');end
if isfile(fullfile(root,'protocol','FREEZE.json'))
 fz=jsondecode(fileread(fullfile(root,'protocol','FREEZE.json')));
 for k=1:numel(fz.Files),assert(strcmp(stage2_sha256(fullfile(root,fz.Files(k).File)),fz.Files(k).SHA256),'Stage2:InputChanged','Frozen protocol/analysis/entry changed');end
end
p=jsondecode(fileread(fullfile(root,'protocol','Final_Protocol.json')));assert(~p.N3Enabled);
if strcmp(phase,'pilot'),matrix='Pilot_Matrix.csv';expected=189;else,matrix='Formal_Matrix.csv';expected=900;end
tasks=readtable(fullfile(root,'protocol',matrix),'TextType','string');assert(height(tasks)==expected);
assert(~any(ismember(tasks.Map,["N3","S3","S4"])));assert(all(ismember(tasks.ID,["B03","B04","B05","B07","B08","B13","B00"])));if strcmp(phase,'formal'),assert(all(ismember(tasks.ID,["B03","B08","B00"])));end;
maps=jsondecode(fileread(fullfile(root,'protocol','Active_Maps.json')));templates=jsondecode(fileread(fullfile(root,'protocol','Frozen_Configurations.json')));
assert(numel(maps)==15&&~any(strcmp({maps.Map},'N3')));
endpointMinimum=inf;
for k=1:height(tasks)
 [v,~,sc]=stage2_task_input(tasks(k,:),root,maps,templates);
 for q=[sc.qStart;sc.qGoal]'
  d=dmu.clearance(q',sc,v);assert(d>=.17,'Stage2:InvalidEndpoint');endpointMinimum=min(endpointMinimum,d);
 end
end
registry=comparison_registry();resolved=cell(7,1);ids=[3 4 5 7 8 13 0];
for k=1:numel(ids)
 if ids(k)==0,name='dmu.run';else,name=registry(ids(k)).functionName;end
 loc=which(name);assert(startsWith(lower(loc),lower(fullfile(root,'runtime'))),'Stage2:WrongNativePath');resolved{k}=struct('Name',name,'Path',loc);
end
required={'quadprog','fmincon','optimoptions','reedsSheppConnection','CM_AuditCandidate','CM_ExplicitSteeringStops','dmu.validate','dmu.timeScale','dmu.track'};
for k=1:numel(required),assert(~isempty(which(required{k})),'Stage2:MissingDependency',required{k});end
report=struct('Passed',true,'Phase',phase,'Tasks',height(tasks),'PlannerCalls',0,'N3Enabled',false,'MinimumEndpointBodyClearance',endpointMinimum,'ResolvedFunctions',{resolved},'MATLAB',version,'Computer',computer,'Toolboxes',ver);
fprintf('PREFLIGHT_PASS phase=%s tasks=%d planner_calls=0\n',phase,height(tasks));
end
