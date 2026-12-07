function result = plot_Fig03_Complete_Process_Outcomes()
% Standalone saved-data plotting; no planner or controller.
root=fileparts(mfilename('fullpath'));
previousPath=path;cleanup=onCleanup(@()path(previousPath));
addpath(fullfile(root,'helpers'));
result=FP_render(root);
end
