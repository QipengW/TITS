function info=plot_Fig01_Planning_Time()
root=fileparts(mfilename('fullpath'));old=path;clean=onCleanup(@()path(old));addpath(fullfile(root,'helpers'),'-begin');info=SA_plot(root);
end
