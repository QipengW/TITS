function [row,efs]=SA_execute(folder,cfg,p,sc,efsBefore,job)
% Real native pipeline followed by the same independent public pipeline.
if ~isfolder(folder),mkdir(folder);end
SA_write_json(fullfile(folder,'started.json'),struct('job',job,'started',datestr(now,30)));
keys={'NativeWall_s','PlanningTime_s','FrontendTime_s','BackendTime_s','PublicTime_s','CompleteTime_s','ExpandedNodes','PSOEvaluations','StrictPSOEvaluations','Length_m','Gears','SteeringStops','SampledClearance_m','PlanLower_m','TrackLower_m','MaxCurvature_1pm','MaxRate_1pm2','Duration_s','RMSLateral_m','MaxLateral_m','TerminalPosition_m','TerminalHeading_rad','MaxSpeed_mps','MaxAccel_mps2','MaxJerk_mps3','MaxSteer_rad','MaxSteerRate_radps','TrackMaxCurvature_1pm','TrackMaxRate_1pm2','RulesBefore','RulesAfter','Created','Merged','Pruned','BestMembership','MeanDensity','Novelty','MeanUtilityBefore','MeanUtilityAfter','MeanActivationAfter','ParameterChangeNorm','QPTrials','PhysicalViolationCount'};
row=job;for k=keys,row.(k{1})=NaN;end
flags={'Executed','NativePlanning','NativeSpatial','RawStrict','Spatial','TimeGenerated','TimePassed','TrackingAttempted','TrackingSafety','TrackingConstraints','TrackingPassed','PhysicalComplete','BudgetOK','FullPassed','QPAvailable','QPApplicable','QPSolved','QPAccepted','EFSUpdated'};
for k=flags,row.(k{1})=false;end
row.Reason='';r=struct();efs=efsBefore;physical=[];tr=struct();tracking=struct();detail=struct();rawAudit=struct();events=struct();errorReport='';
row.RulesBefore=numel(efsBefore.rules);row.MeanUtilityBefore=mean([efsBefore.rules.utility]);
allClock=tic;
try
 nativeClock=tic;[r,efs]=dmu.run(cfg,sc,efsBefore,struct());row.NativeWall_s=toc(nativeClock);row.Executed=true;
 row.FrontendTime_s=r.frontendTime;row.BackendTime_s=r.backendTime;
 row.PlanningTime_s=max(0,row.NativeWall_s-r.timingTime-r.trackingTime);
 row.NativePlanning=r.planningSuccess;row.NativeSpatial=r.safetyAccepted;row.ExpandedNodes=r.expandedNodes;
 row.QPAvailable=field(r.qp,'available',false);row.QPApplicable=field(r.qp,'applicable',false);row.QPSolved=field(r.qp,'solverSuccess',false);row.QPAccepted=field(r.qp,'candidateAccepted',false);row.QPTrials=field(r.qp,'trials',NaN);
 for name={'pilot','replan'}
  if isfield(r,name{1})&&isfield(r.(name{1}),'terminal')
   t=r.(name{1}).terminal;
   if isnan(row.PSOEvaluations),row.PSOEvaluations=0;row.StrictPSOEvaluations=0;end
   row.PSOEvaluations=row.PSOEvaluations+field(t,'psoEvaluations',0);row.StrictPSOEvaluations=row.StrictPSOEvaluations+field(t,'strictEvaluations',0);
  end
 end
 publicClock=tic;
 if ~isempty(r.rawPath),rawAudit=CM_AuditCandidate(r.rawPath,sc,cfg);row.RawStrict=rawAudit.strictAccepted;end
 if ~isempty(r.finalPath)
  [physical,events]=CM_ExplicitSteeringStops(r.finalPath,cfg);
  [row.Spatial,detail]=dmu.validate(physical,sc,cfg);row.Reason=strjoin(detail.reasons,', ');
  if isfield(detail,'metrics')&&isfield(detail.metrics,'clearanceLowerBound')
   m=detail.metrics;row.PlanLower_m=m.clearanceLowerBound;row.SampledClearance_m=m.sampledMinClearance;
   row.MaxCurvature_1pm=m.maxCurvature;row.MaxRate_1pm2=m.maxCurvatureRate;
   if row.Spatial,row.Length_m=m.pathLength;row.Gears=m.gearSwitches;row.SteeringStops=m.stationarySteeringEvents;end
  end
  if row.Spatial
   tr=dmu.timeScale(physical,cfg);row.TimeGenerated=true;row.Duration_s=tr.duration;
   row.TimePassed=tr.limitsOK&&tr.stationaryStopOK&&tr.cuspStopOK&&tr.distanceIntegrationError/max(tr.pathLength,eps)<.002;
   if row.TimePassed
    row.TrackingAttempted=true;tracking=dmu.track(tr,sc,cfg);m=tracking.metrics;
    row.TrackingSafety=m.collisionFree;row.TrackingConstraints=m.actuatorLimitsOK&&m.gearStopOK&&m.curvatureBoundOK&&m.curvatureRateBoundOK&&m.kinematicResidualOK;
    row.TrackingPassed=m.success;row.TrackLower_m=m.clearanceLowerBound;row.RMSLateral_m=m.rmsLateralError;row.MaxLateral_m=m.maxLateralError;
    row.TerminalPosition_m=m.terminalPositionError;row.TerminalHeading_rad=m.terminalHeadingError;
    row.MaxSpeed_mps=m.maxSpeed;row.MaxAccel_mps2=m.maxAccel;row.MaxJerk_mps3=m.maxJerk;row.MaxSteer_rad=m.maxSteer;row.MaxSteerRate_radps=m.maxSteerRate;
    row.TrackMaxCurvature_1pm=m.maxCurvature;row.TrackMaxRate_1pm2=m.maxCurvatureRate;
   end
  end
 else,row.Reason=r.failureReason;end
 row.PublicTime_s=toc(publicClock);
 row.PhysicalComplete=row.Spatial&&row.TimePassed&&row.TrackingAttempted&&row.TrackingPassed;
 row.BudgetOK=row.PlanningTime_s<=p.nativeBudgetSeconds+p.budgetGraceSeconds;
 row.FullPassed=row.PhysicalComplete&&row.BudgetOK;
 if ~row.BudgetOK,row.Reason=[row.Reason '; planning time budget exceeded'];end
 if row.TimeGenerated&&~row.TimePassed,row.Reason=[row.Reason '; timing rejected'];end
 if row.TrackingAttempted&&~row.TrackingPassed,row.Reason=[row.Reason '; tracking rejected (see metrics)'];end
 if isfield(r.efsInfo,'updated')
  e=r.efsInfo;row.EFSUpdated=e.updated;row.Created=e.created;row.Merged=e.merged;row.Pruned=e.pruned;
  if isfield(e,'prediction')
   a=e.prediction;row.BestMembership=a.bestMembership;row.MeanDensity=mean(a.localDensity);row.Novelty=a.novelty;
  end
 end
 row.RulesAfter=numel(efs.rules);row.MeanUtilityAfter=mean([efs.rules.utility]);row.MeanActivationAfter=mean([efs.rules.activationEMA]);
 if isfield(r,'params'),[~,before]=dmu.efsParameterPolicy([],cfg,0);[~,after]=dmu.efsParameterPolicy(r.params,cfg,0);row.ParameterChangeNorm=norm((after.vector-before.vector)./max(before.upper-before.lower,eps));end
 % Count violated criterion types, not collision events. Unattempted = NaN.
 if ~isempty(physical)&&isfield(detail,'metrics')
  row.PhysicalViolationCount=double(~detail.collisionFree)+double(~detail.curvatureOK)+double(~detail.curvatureRateOK)+double(~detail.kinematicsOK);
  if row.TrackingAttempted,row.PhysicalViolationCount=row.PhysicalViolationCount+double(~row.TrackingSafety)+double(~row.TrackingConstraints);end
 end
catch ME
 errorReport=getReport(ME,'extended','hyperlinks','off');row.Reason=[row.Reason '; ' ME.identifier ': ' ME.message];
end
row.CompleteTime_s=toc(allClock);
save(fullfile(folder,'result.mat'),'row','r','efsBefore','efs','physical','tr','tracking','detail','rawAudit','events','cfg','p','sc','job','errorReport','-v7');
if isfield(r,'rawPath')&&~isempty(r.rawPath),writematrix(r.rawPath,fullfile(folder,'native_raw.csv'));end
if isfield(r,'finalPath')&&~isempty(r.finalPath),writematrix(r.finalPath,fullfile(folder,'native_final.csv'));end
if ~isempty(physical),writematrix(physical,fullfile(folder,'physical.csv'));end
if isfield(tr,'samples'),writetable(array2table(tr.samples,'VariableNames',tr.columns),fullfile(folder,'reference.csv'));end
if isfield(tracking,'samples'),writetable(array2table(tracking.samples,'VariableNames',tracking.columns),fullfile(folder,'tracking.csv'));writetable(array2table(tracking.reference,'VariableNames',tr.columns),fullfile(folder,'tracking_reference.csv'));end
writematrix(sc.obstacles,fullfile(folder,'obstacles.csv'));
writetable(struct2table(row,'AsArray',true),fullfile(folder,'record.csv'));SA_write_json(fullfile(folder,'record.json'),row);
fprintf('DONE %s width=%.1f seed=%d full=%d rules=%d->%d time=%.2fs %s\n',job.RunID,job.Width_m,job.Seed,row.FullPassed,row.RulesBefore,row.RulesAfter,row.CompleteTime_s,row.Reason);
end
function x=field(s,k,fallback)
x=fallback;if isfield(s,k),x=s.(k);end
end
