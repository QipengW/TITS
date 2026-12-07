function result = plot_Fig15_Maneuver_Efficiency()
% Standalone saved-data plotting; no planner or controller.
root=fileparts(mfilename('fullpath'));
previousPath=path;cleanup=onCleanup(@()path(previousPath));
addpath(fullfile(root,'helpers'));
result=FP_render(root);
end
