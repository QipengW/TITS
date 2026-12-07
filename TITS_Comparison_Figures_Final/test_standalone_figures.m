function report=test_standalone_figures(indices)
% Copy each complete folder to a new temp directory and rerun in isolation.
root=fileparts(mfilename('fullpath'));items=jsondecode(fileread(fullfile(root,'audit','figure_manifest.json')));
testRoot=tempname;mkdir(testRoot);previousPath=path;previousFolder=pwd;
cleanup=onCleanup(@()restoreState(previousPath,previousFolder));
report=struct('name',{},'success',{},'seconds',{},'testDirectory',{},'helperPath',{},'error',{});
if nargin<1,indices=1:numel(items);else,report=jsondecode(fileread(fullfile(root,'audit','standalone_generation.json')));report=reshape(report,1,[]);end
for i=indices
 folder=fullfile(testRoot,items(i).Figure);copyfile(fullfile(root,items(i).Folder),folder);
 restoredefaultpath;clear FP_render FP_clearance;cd(folder);addpath(folder);stage=tic;
 try
  clear(['plot_' items(i).Figure]);
  actual=feval(['plot_' items(i).Figure]);
  assert(strcmp(actual.dataRoot,folder),'Plot resolved data outside standalone directory');
  assert(startsWith(actual.renderSource,folder),'Renderer resolved outside standalone directory');
  helperPath=fullfile(folder,'helpers','FP_render.m');assert(isfile(helperPath));
  row=struct('name',items(i).Figure,'success',true,'seconds',toc(stage),'testDirectory',folder,'helperPath',helperPath,'error','');
 catch ME
  row=struct('name',items(i).Figure,'success',false,'seconds',toc(stage),'testDirectory',folder,'helperPath','','error',getReport(ME,'extended','hyperlinks','off'));
 end
 existing=find(strcmp({report.name},row.name),1);if isempty(existing),report(end+1)=row;else,report(existing)=row;end %#ok<AGROW>
 fid=fopen(fullfile(root,'audit','standalone_generation.json'),'w');fprintf(fid,'%s',jsonencode(report));fclose(fid);
 fprintf('STANDALONE_DONE %s success=%d\n',row.name,row.success);
end
save(fullfile(root,'audit','standalone_generation.mat'),'report','testRoot');
assert(all([report.success]),'Standalone figure test failed');
end
function restoreState(p,d)
path(p);cd(d);
end
