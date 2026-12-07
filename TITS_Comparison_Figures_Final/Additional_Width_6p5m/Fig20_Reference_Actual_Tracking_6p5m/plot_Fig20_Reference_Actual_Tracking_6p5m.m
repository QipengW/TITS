function result = plot_Fig20_Reference_Actual_Tracking_6p5m()
% Standalone saved-data plotting; no planner or controller.
root=fileparts(mfilename('fullpath'));
previousPath=path;cleanup=onCleanup(@()path(previousPath));
addpath(fullfile(root,'helpers'));
result=FP_render(root);
end
