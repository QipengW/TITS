function matlab_selftest
% Exercises dry-run, dependency resolution, adapter formats and approval gates.
root=fileparts(mfilename('fullpath'));qa=struct('PlannerCalls',0,'Passed',false);
qa.Pilot=stage2_preflight('pilot');qa.Formal=stage2_preflight('formal');
for phase={'pilot','formal'}
 blocked=false;
 try,run_stage2_batch(phase{1},'execute',1);catch ME,blocked=strcmp(ME.identifier,'Stage2:NotApproved');end
 assert(blocked,'Stage2:GateFailure','Unapproved execution was not rejected');
end
for name={'Stage2_Pilot','Stage2_Formal'}
 assert(isempty(dir(fullfile(root,name{1},'runs','**','record.json'))));assert(isempty(dir(fullfile(root,name{1},'runs','**','started.json'))));
end
% Two real archived adapter examples; never run a planner or tracker.
historical=fullfile(fileparts(root),'DMU_EFS_Park_Static_Obstacle_Experiments_Final');ids={'B00','B03'};adapter={};
for k=1:2
 d=load(fullfile(historical,'runs','narrow_perpendicular',ids{k},'width_5.5m','rep_001','result.mat'));
 [p,~]=CM_ExplicitSteeringStops(d.nativeFinal,d.validCfg);assert(isequal(size(p),size(d.physical))&&max(abs(p(:)-d.physical(:)))<1e-10);
 [ok,detail]=dmu.validate(p,d.sc,d.validCfg);assert(ok);adapter{k}=struct('ID',ids{k},'OutputMatchesArchivedPhysical',true,'Validated',ok,'PhysicalClearanceLB',detail.metrics.clearanceLowerBound);
end
% Check JSON round-trip parameter orientation against the original native cfg.
tasks=readtable(fullfile(root,'protocol','Pilot_Matrix.csv'),'TextType','string');
for id={'B03','B00'}
 task=tasks(find(tasks.ID==id{1},1),:);[v,c,~]=stage2_task_input(task,root);d=load(fullfile(historical,'runs','narrow_perpendicular',id{1},'width_5.5m','rep_001','result.mat'));
 assert(isequaln(v.pso,d.validCfg.pso));if strcmp(id{1},'B03'),assert(isequaln(c.pso,d.cfg.pso)&&isequaln(c.param,d.cfg.param));end
 assert(isequal(size(v.tracking.initialError),[1 3]));
end
qa.AdapterFixtures=adapter;qa.PilotRecords=0;qa.FormalRecords=0;qa.UnauthorizedPilotBlocked=true;qa.UnauthorizedFormalBlocked=true;qa.JSONParameterShapesPreserved=true;qa.Passed=true;
fid=fopen(fullfile(root,'selftest','MATLAB_Selftest_QA.json'),'w');fprintf(fid,'%s',jsonencode(qa));fclose(fid);
plot_stage2_outputs(fullfile(root,'selftest'));fprintf('MATLAB_ENTRY_SELFTEST_PASS planner_calls=0\n');
end
