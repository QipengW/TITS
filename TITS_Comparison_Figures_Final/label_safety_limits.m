function label_safety_limits()
% Explicit threshold/physical-limit labels; no data changes.
root=fileparts(mfilename('fullpath'));items=jsondecode(fileread(fullfile(root,'audit','figure_manifest.json')));selected=[12 13 14 16 17 19 24 29 34 39];
for i=selected
 previousPath=path;addpath(fullfile(root,items(i).Folder));clear FP_render FP_clearance;
 feval(['plot_' items(i).Figure]);path(previousPath);
end
test_standalone_figures(selected);
end
