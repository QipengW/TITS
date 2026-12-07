function info=plot_Fig09_EFS_Path_Length()
root=fileparts(mfilename('fullpath'));old=path;clean=onCleanup(@()path(old));addpath(fullfile(root,'helpers'),'-begin');info=SA_plot(root);
end
