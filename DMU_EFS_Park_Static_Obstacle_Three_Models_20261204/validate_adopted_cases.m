function qa=validate_adopted_cases
% Independent, read-only MATLAB comparison of actual saved inputs. No planner.
root=fileparts(mfilename('fullpath'));stage2_preflight('formal');
items=jsondecode(fileread(fullfile(root,'protocol','Adopted_Records.json')));
tasks=readtable(fullfile(root,'protocol','Formal_Matrix.csv'),'TextType','string');
assert(height(tasks)==900&&all(ismember(tasks.ID,["B03","B08","B00"])));
rows=cell(numel(items),1);core=0;
for k=1:numel(items)
 entry=items(k);folder=fullfile(root,strrep(entry.Folder,'/',filesep));
 for f=1:numel(entry.Files),assert(strcmp(stage2_sha256(fullfile(folder,entry.Files(f).File)),entry.Files(f).SHA256),'Reduced:AdoptedFileChanged');end
 d=load(fullfile(folder,'result.mat'));j=jsondecode(fileread(fullfile(folder,'record.json')));
 select=tasks.Map==string(j.Map)&tasks.ID==string(j.ID)&tasks.Width_m==j.Width_m&tasks.Replicate==j.Replicate;
 assert(nnz(select)==1);task=tasks(select,:);[v,cfg,sc]=stage2_task_input(task,root);
 assert(isequaln(orderfields(d.sc),orderfields(sc)),'Reduced:ScenarioNotIdentical');
 assert(isequaln(orderfields(nooutput(d.cfg)),orderfields(nooutput(cfg))),'Reduced:NativeCfgNotIdentical');
 assert(isequaln(orderfields(nooutput(d.validCfg)),orderfields(nooutput(v))),'Reduced:ValidationCfgNotIdentical');
 assert(j.AlgorithmSeed==task.AlgorithmSeed&&strcmp(j.Phase,'formal')&&strcmp(j.Origin,'NEW_EXECUTION'));
 started=jsondecode(fileread(fullfile(folder,'started.json')));assert(strcmp(started.freezeSHA256,entry.OriginalFreezeSHA256));
 rows{k}=struct('Folder',entry.Folder,'Passed',true,'OnlyIgnoredConfigurationField','top-level outputDir','SourceRawFilesHashVerified',true,'Seed',j.AlgorithmSeed,'PlanningBudgetPassed',j.NativeBudgetOK,'OriginalCorePhysicalPassed',j.CorePhysicalPassed);
 core=core+double(j.CorePhysicalPassed);
end
qa=struct('Passed',true,'Cases',numel(items),'PlannerCalls',0,'CorePassedAmongAdopted',core,'NoOutcomeFiltering',true,'ScenarioAndNativeCfgAndValidationCfgIdentical',true,'FilesUnmodified',true,'Details',{rows});
fid=fopen(fullfile(root,'selftest','Adopted_Inputs_MATLAB_QA.json'),'w','n','UTF-8');assert(fid>=0);fprintf(fid,'%s',jsonencode(qa));fclose(fid);
fprintf('ADOPTED_INPUTS_PASS cases=%d planner_calls=0\n',numel(items));
end
function value=nooutput(value)
if isfield(value,'outputDir'),value=rmfield(value,'outputDir');end
end
