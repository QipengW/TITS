function run_parameter_sensitivity(maxNew)
% 225 independent cold-start runs; defaults shared across six OAT scans.
if nargin<1,maxNew=inf;end
root=fileparts(mfilename('fullpath'));[base,p,scan]=sensitivity_config();SA_manifest(root,'oat');count=0;
settings=struct('id','default','value',1,'default',1);
for a=1:numel(scan.parameters)
 q=scan.parameters(a);if ~strcmp(q.experiment,'oat'),continue;end
 for value=q.values(:)'
  if value==q.default,continue;end
  settings(end+1)=struct('id',q.id,'value',value,'default',q.default); %#ok<AGROW>
 end
end
for seed=scan.seeds(:)'
 for width=scan.widths(:)'
  % Deterministic permutation avoids always assigning low settings first.
  order=1:numel(settings);if mod(seed+round(width*2),2),order=[1,numel(settings):-1:2];end
  for k=order
   q=settings(k);runID=sprintf('%s_%s_w%02d_s%02d',q.id,strrep(num2str(q.value,'%.8g'),'.','p'),round(width*10),seed);
   folder=fullfile(root,'runs','oat',runID);
   if isfile(fullfile(folder,'record.json')),continue;end
   assert(~isfile(fullfile(folder,'started.json')),'Interrupted incomplete run exists; preserve it and resolve explicitly before resume: %s',folder);
   if count>=maxNew,return;end
   cfg=SA_apply(base,q.id,q.value);cfg.seed=seed;sc=dmu.scenario('narrow_perpendicular',cfg,struct('laneWidth',width));
   job=struct('Design','oat','Parameter',q.id,'Value',q.value,'Default',q.default,'Width_m',width,'Seed',seed,'Task',0,'Scenario',sc.name,'RunID',runID);
   SA_execute(folder,cfg,p,sc,dmu.efsInit(cfg),job);count=count+1;
  end
 end
end
end
