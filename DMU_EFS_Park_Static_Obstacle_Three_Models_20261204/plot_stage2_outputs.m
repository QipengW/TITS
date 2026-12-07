function plot_stage2_outputs(varargin)
root=fileparts(mfilename('fullpath'));q=jsondecode(fileread(fullfile(root,'Stage2_Formal','completion.json')));assert(q.completed==900&&q.audited==900&&q.integrityPassed,'Reduced:IncompleteData');
addpath(fullfile(root,'publication'));render_publication_batch(fullfile(root,'DMU_EFS_Park_Static_Obstacle_Final_Figures'));
end
