function result = plot_Fig12_Tracking_Error()
% Standalone saved-data plotting; no planner or controller.
root=fileparts(mfilename('fullpath'));
previousPath=path;cleanup=onCleanup(@()path(previousPath));
addpath(fullfile(root,'helpers'));
result=FP_render(root);
end
