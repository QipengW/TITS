function run_efs_sensitivity_stream(maxNew)
% 17 paired 30-task streams; a single shared default stream (510 real tasks).
if nargin<1,maxNew=inf;end
root=fileparts(mfilename('fullpath'));[base,p,scan]=sensitivity_config();SA_manifest(root,'stream');count=0;
settings=struct('id','default','value',1,'default',1);
for a=1:numel(scan.parameters)
 q=scan.parameters(a);if ~strcmp(q.experiment,'stream'),continue;end
 for value=q.values(:)'
  if value==q.default,continue;end
  settings(end+1)=struct('id',q.id,'value',value,'default',q.default); %#ok<AGROW>
 end
end
initial=dmu.efsInit(base); % identical EFS state even for covariance-scale scan
for k=1:numel(settings)
 q=settings(k);cfg=SA_apply(base,q.id,q.value);efs=initial;
 streamID=sprintf('%s_%s',q.id,strrep(num2str(q.value,'%.8g'),'.','p'));
 for task=1:scan.streamLength
  % Full Cartesian 5 widths x 5 existing obstacle maps in first 25 tasks.
  width=4.5+.5*mod(task-1,5);name=scan.streamNames{1+mod(floor((task-1)/5),5)};seed=1000+task;cfg.seed=seed;
  runID=sprintf('%s_task%03d',streamID,task);folder=fullfile(root,'runs','stream',runID);
  if isfile(fullfile(folder,'record.json')),d=load(fullfile(folder,'result.mat'),'efs');efs=d.efs;continue;end
  assert(~isfile(fullfile(folder,'started.json')),'Interrupted incomplete stream task: preserve and resolve explicitly: %s',folder);
  if count>=maxNew,return;end
  sc=dmu.scenario(name,cfg,struct('laneWidth',width));
  job=struct('Design','stream','Parameter',q.id,'Value',q.value,'Default',q.default,'Width_m',width,'Seed',seed,'Task',task,'Scenario',sc.name,'RunID',runID);
  [~,efs]=SA_execute(folder,cfg,p,sc,efs,job);count=count+1;
 end
end
end
