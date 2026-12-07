function repair_early_layouts()
% Re-export figures affected by visual-review layout corrections, saved data only.
root=fileparts(mfilename('fullpath'));items=jsondecode(fileread(fullfile(root,'audit','figure_manifest.json')));
report=struct('name',{},'success',{},'seconds',{});
selected=[1:9 16:19 21:24 26:29 31:34 36:39];
for i=selected
 previousPath=path;addpath(fullfile(root,items(i).Folder));clear FP_render FP_clearance;stage=tic;
 feval(['plot_' items(i).Figure]);path(previousPath);
 report(end+1)=struct('name',items(i).Figure,'success',true,'seconds',toc(stage)); %#ok<AGROW>
end
fid=fopen(fullfile(root,'audit','visual_layout_repairs.json'),'w');fprintf(fid,'%s',jsonencode(report));fclose(fid);
test_standalone_figures(selected);
end
