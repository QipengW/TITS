function info=plot_Fig03_Tracking_Error()
root=fileparts(mfilename('fullpath'));old=path;clean=onCleanup(@()path(old));addpath(fullfile(root,'helpers'),'-begin');info=SA_plot(root);
end
