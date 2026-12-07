function batch=run_stage2_batch(phase,mode,maxNew)
% Default is DRY RUN. Execution requires explicit phase approval bound to freeze.
if nargin<1,phase='pilot';end
if nargin<2,mode='dry-run';end
if nargin<3,maxNew=inf;end
root=fileparts(mfilename('fullpath'));assert(ismember(phase,{'pilot','formal'}));assert(ismember(mode,{'dry-run','execute'}));
if strcmp(mode,'dry-run'),stage2_preflight(phase);batch='';return;end
approval=jsondecode(fileread(fullfile(root,'execution_approval.json')));
field=[phase 'Approved'];assert(approval.(field),'Stage2:NotApproved','This phase has not been confirmed. No planner dispatched.');
fz=fullfile(root,'protocol','FREEZE.json');assert(isfile(fz));assert(strcmp(approval.protocolSHA256,stage2_sha256(fz)),'Stage2:ApprovalDoesNotMatchFreeze');
assert(strcmp(phase,'formal'),'Stage2:InheritedPilot','The complete 189-case selection pilot is inherited and must not be rerun.');
q=jsondecode(fileread(fullfile(root,'protocol','Selection_Pilot_QA.json')));assert(q.Passed&&q.Completed==189&&q.Audited==189);
q=jsondecode(fileread(fullfile(root,'selftest','Adopted_Inputs_MATLAB_QA.json')));assert(q.Passed,'Stage2:AdoptionNotValidated');
stage2_preflight(phase);label=[upper(phase(1)) phase(2:end)];batch=fullfile(root,['Stage2_' label]);
if strcmp(phase,'pilot'),file='Pilot_Matrix.csv';else,file='Formal_Matrix.csv';end
tasks=readtable(fullfile(root,'protocol',file),'TextType','string');registry=comparison_registry();count=0;
manifest=fullfile(batch,'manifest.json');
if isfile(manifest),x=jsondecode(fileread(manifest));assert(strcmp(x.freezeSHA256,stage2_sha256(fz)),'Stage2:BatchVersionChanged');
else,writej(manifest,struct('phase',phase,'freezeSHA256',stage2_sha256(fz),'expected',height(tasks),'origin','NEW_EXECUTION','created',datestr(now,30),'matlab',version));end
diary(fullfile(batch,'matlab_execution.log'));cleanup=onCleanup(@()diary('off'));
for k=1:height(tasks)
 if isfile(fullfile(root,'STOP_AFTER_CURRENT_TASK')),fprintf('USER_STOP_BETWEEN_TASKS\n');break;end
 task=tasks(k,:);folder=fullfile(batch,'runs',char(task.Map),char(task.ID),sprintf('width_%.1fm',task.Width_m),sprintf('rep_%03d',task.Replicate));
 if isfile(fullfile(folder,'record.json')),continue;end
 assert(~isfile(fullfile(folder,'started.json')),'Stage2:InterruptedAttempt','Unresolved started attempt: preserve and investigate, no silent retry');
 if count>=maxNew,break;end
 if ~isfolder(folder),mkdir(folder);end
 writej(fullfile(folder,'started.json'),struct('created',datestr(now,30),'freezeSHA256',stage2_sha256(fz),'origin','NEW_EXECUTION'));
 [validCfg,cfg,sc]=stage2_task_input(task,root);validCfg.outputDir=folder;if strcmp(task.ID,"B00"),cfg.outputDir=folder;end
 id=str2double(extractAfter(task.ID,'B'));rng(task.AlgorithmSeed,'twister');p=jsondecode(fileread(fullfile(root,'protocol','Final_Protocol.json')));
 row=struct('ID',char(task.ID),'Map',char(task.Map),'Width_m',task.Width_m,'Replicate',task.Replicate,'AlgorithmSeed',task.AlgorithmSeed,'Phase',phase,'Origin','NEW_EXECUTION','Executed',true,'NativeAttempted',false,'NativeBudgetOK',false,'NativePlanningSuccess',false,'SpatialPassed',false,'TimePassed',false,'TrackingAttempted',false,'TrackingPassed',false,'CorePhysicalPassed',false,'IndependentAuditPending',true,'AuthoritativeFullPassedLocation','audit.json and All_Results.csv','Reason','','ExceptionPhase','','ExceptionID','','PlanningComputeTime_s',NaN,'NativeWallTime_s',NaN,'FrontendTime_s',NaN,'BackendTime_s',NaN,'NativeTimingTime_s',0,'NativeTrackingTime_s',0,'PublicEvaluationTime_s',NaN,'AccountingWallCompute_s',NaN);
 nativeRaw=[];nativeOptimized=[];nativeFinal=[];physical=[];tr=struct();tracking=struct();r=struct();efs=[];initial=struct();rawAudit=struct();events=struct();detail=struct();errorReport='';allClock=tic;stageName='native';nativeClock=tic;
 try
  row.NativeAttempted=true;
  if id==0
   [r,efs]=dmu.run(validCfg,sc,[],struct());nativeRaw=r.rawPath;nativeFinal=r.finalPath;row.NativePlanningSuccess=r.planningSuccess;
   if isfield(r.qp,'candidateAccepted')&&r.qp.candidateAccepted,nativeOptimized=r.finalPath;end
   row.FrontendTime_s=r.frontendTime;row.BackendTime_s=r.backendTime;row.NativeTimingTime_s=r.timingTime;row.NativeTrackingTime_s=r.trackingTime;
  else
   r=feval(registry(id).functionName,cfg,sc);nativeFinal=r.finalPath;row.NativePlanningSuccess=r.success;
   if isfield(r.extra,'nativeRawPath'),nativeRaw=r.extra.nativeRawPath;end
   if isfield(r.extra,'nativeOptimizedPath'),nativeOptimized=r.extra.nativeOptimizedPath;end
   fields={'frontendTime','backendTime','nativeTimingTime','nativeTrackingTime'};targets={'FrontendTime_s','BackendTime_s','NativeTimingTime_s','NativeTrackingTime_s'};
   for j=1:numel(fields),if isfield(r.extra,fields{j}),row.(targets{j})=r.extra.(fields{j});end;end
  end
  row.NativeWallTime_s=toc(nativeClock);row.PlanningComputeTime_s=max(0,row.NativeWallTime_s-row.NativeTimingTime_s-row.NativeTrackingTime_s);row.NativeBudgetOK=row.PlanningComputeTime_s<=121;
  stageName='public_adapter';publicClock=tic;
  if isempty(nativeFinal),row.Reason='No native final candidate';else
   initial=CM_AuditCandidate(nativeFinal,sc,validCfg);if ~isempty(nativeRaw),rawAudit=CM_AuditCandidate(nativeRaw,sc,validCfg);end
   [physical,events]=CM_ExplicitSteeringStops(nativeFinal,validCfg);
   if ~isempty(physical)
    [row.SpatialPassed,detail]=dmu.validate(physical,sc,validCfg);
    if row.SpatialPassed
     stageName='common_time_scaling';tr=dmu.timeScale(physical,validCfg);row.TimePassed=tr.limitsOK&&tr.stationaryStopOK&&tr.cuspStopOK&&tr.distanceIntegrationError/max(tr.pathLength,eps)<.002;
     if row.TimePassed,stageName='common_tracking';row.TrackingAttempted=true;tracking=dmu.track(tr,sc,validCfg);row.TrackingPassed=tracking.metrics.success;end
    else,row.Reason=strjoin(detail.reasons,', ');end
   else,row.Reason=events.reason;end
  end
  row.PublicEvaluationTime_s=toc(publicClock);row.CorePhysicalPassed=row.SpatialPassed&&row.TimePassed&&row.TrackingAttempted&&row.TrackingPassed;
  if ~row.NativeBudgetOK,row.Reason=[char(row.Reason) '; native budget exceeded'];end
 catch ME
  row.ExceptionPhase=stageName;row.ExceptionID=ME.identifier;row.Reason=ME.message;errorReport=getReport(ME,'extended','hyperlinks','off');
  if isnan(row.PlanningComputeTime_s),row.NativeWallTime_s=toc(nativeClock);row.PlanningComputeTime_s=row.NativeWallTime_s;row.NativeBudgetOK=row.PlanningComputeTime_s<=121;end
 end
 row.AccountingWallCompute_s=toc(allClock);
 save(fullfile(folder,'result.mat'),'row','task','r','cfg','validCfg','sc','p','nativeRaw','nativeOptimized','nativeFinal','physical','tr','tracking','efs','initial','rawAudit','events','detail','errorReport','-v7');
 try
  exportp(folder,'native_raw_path.csv',nativeRaw);exportp(folder,'native_optimized_path.csv',nativeOptimized);exportp(folder,'native_final_path.csv',nativeFinal);exportp(folder,'public_physical_path.csv',physical);
  if isfield(tr,'samples'),writetable(array2table(tr.samples,'VariableNames',tr.columns),fullfile(folder,'public_reference.csv'));end
  if isfield(tracking,'samples'),writetable(array2table(tracking.samples,'VariableNames',tracking.columns),fullfile(folder,'public_tracking.csv'));writetable(array2table(tracking.reference,'VariableNames',tr.columns),fullfile(folder,'public_tracking_reference.csv'));end
 catch ME,row.Reason=[char(row.Reason) '; export exception: ' ME.message];row.ExceptionPhase='export';row.ExceptionID=ME.identifier;row.CorePhysicalPassed=false;save(fullfile(folder,'result.mat'),'row','-append');end
 writej(fullfile(folder,'record.json'),row);count=count+1;fprintf('TASK_RECORDED %s %s %.1f rep=%d budget=%d core=%d independent_audit_pending=1\n',char(task.Map),char(task.ID),task.Width_m,task.Replicate,row.NativeBudgetOK,row.CorePhysicalPassed);
end
end
function writej(file,value)
tmp=[file '.tmp'];fid=fopen(tmp,'w','n','UTF-8');assert(fid>=0);fprintf(fid,'%s',jsonencode(value));fclose(fid);movefile(tmp,file);
end
function exportp(folder,name,p)
if isempty(p),return;end
if size(p,2)==5,cols={'x','y','theta','gear','kappa'};else,cols={'x','y','theta','nativeDirection'};end
writetable(array2table(p,'VariableNames',cols),fullfile(folder,name));
end
