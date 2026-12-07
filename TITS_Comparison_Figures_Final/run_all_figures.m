function report=run_all_figures()
% Generate each standalone figure using only its own saved inputs.
root=fileparts(mfilename('fullpath'));items=jsondecode(fileread(fullfile(root,'audit','figure_manifest.json')));
report=struct('name',{},'success',{},'seconds',{},'error',{});
for i=1:numel(items)
 folder=fullfile(root,items(i).Folder);previousPath=path;stage=tic;
 try
  addpath(folder);clear FP_render FP_clearance;
  feval(['plot_' items(i).Figure]);
  row=struct('name',items(i).Figure,'success',true,'seconds',toc(stage),'error','');
 catch ME
  row=struct('name',items(i).Figure,'success',false,'seconds',toc(stage),'error',getReport(ME,'extended','hyperlinks','off'));
  fprintf('FIGURE_ERROR %s %s\n',row.name,ME.message);
 end
 path(previousPath);report(end+1)=row; %#ok<AGROW>
 fid=fopen(fullfile(root,'audit','matlab_generation.json'),'w');fprintf(fid,'%s',jsonencode(report));fclose(fid);
end
save(fullfile(root,'audit','matlab_generation.mat'),'report');
assert(all([report.success]),'Some figure programs failed; inspect audit/matlab_generation.json');
end
