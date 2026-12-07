function setup_paths()
%SETUP_PATHS Add all comparison-model code to the MATLAB path.
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'common'));
addpath(fullfile(root,'proposed_model'));
addpath(genpath(fullfile(root,'baselines')));
end
