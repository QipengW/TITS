function audit_parameter_effects()
% Mechanism probes on SAVED genuine risk inputs, never synthetic successes.
root=fileparts(mfilename('fullpath'));[base,~,scan]=sensitivity_config();o=dmu.efsOptions(base);
opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex');keys=properties(opts);solver=struct();
for j=1:numel(keys)
 value=opts.(keys{j});
 if isnumeric(value)&&any(~isfinite(value(:))),value=mat2str(value);
 elseif ~(isnumeric(value)||islogical(value)||ischar(value)||isstring(value)),value=['Object class: ' class(value)];end
 solver.(keys{j})=value;
end
SA_write_json(fullfile(root,'audit','effective_configuration.json'),struct('cfg',base,'efsOptions',o,'qpSolver',solver));
d=load(fullfile(root,'runs','oat','default_1_w45_s01','result.mat'));
features=dmu.riskFeatures(d.r.rawPath,d.sc,base,struct('expandedNodes',d.row.ExpandedNodes,'bridgeError',0));
rows={};
for a=1:numel(scan.parameters)
 q=scan.parameters(a);
 for v=q.values(:)'
  cfg=SA_apply(base,q.id,v);[x,t]=dmu.riskTransport(features,cfg,true);
  if strcmp(q.experiment,'stream'),initial=d.efsBefore;else,initial=dmu.efsInit(cfg);end
  [p,info]=dmu.efsPredict(initial,x,cfg,'dmu');[p,s]=dmu.supervise(p,d.r.rawPath,d.sc,cfg,true);
  [~,policy]=dmu.efsParameterPolicy(p,cfg,0);
  row=struct('Parameter',q.id,'Value',v,'Transport',x,'Novelty',info.novelty,'Membership',info.bestMembership,'DirectionStrength',s.correctiveStrength,'OutputVector',policy.vector,'Note','Diagnostic on one saved path, not a new parking experiment or planning success');
  rows{end+1}=row; %#ok<AGROW>
 end
end
SA_write_json(fullfile(root,'audit','saved_path_parameter_probes.json'),rows);
end
