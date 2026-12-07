function render_publication_batch(root)
% Render figures sequentially in one MATLAB process, outside planner timing.
folders=dir(fullfile(root,'*Fig*'));errors={};assert(any([folders.isdir]),'Publication:NoFigureDirectories');
% Windows Perl used by restoredefaultpath does not support C.UTF-8.
% This affects only this plotting process, not algorithm parameters or data.
oldLC=getenv('LC_ALL');oldLang=getenv('LANG');localeCleanup=onCleanup(@()restorelocale(oldLC,oldLang));setenv('LC_ALL','C');setenv('LANG','C');
working=fullfile(root,'standalone_working_directory');if ~isfolder(working),mkdir(working);end
previous=pwd;cleanup=onCleanup(@()cd(previous));cd(working);
for k=1:numel(folders)
 if ~folders(k).isdir,continue;end
 p=fullfile(root,folders(k).name);drivers=dir(fullfile(p,'plot_*.m'));if isempty(drivers),continue;end
 restoredefaultpath;clear render_final_figure;addpath(p);[~,name]=fileparts(drivers(1).name);
 try,feval(name);catch ME,errors{end+1}=struct('Figure',folders(k).name,'Error',getReport(ME,'extended','hyperlinks','off'));fprintf('PUBLICATION_RENDER_ERROR %s: %s\n',folders(k).name,ME.message);close all;end
end
fid=fopen(fullfile(root,'Render_Errors.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(errors));fclose(fid);
assert(isempty(errors),'Publication:FigureFailure','One or more figures failed. Actual data retained; inspect Render_Errors.json.');
end
function restorelocale(lc,lang)
setenv('LC_ALL',lc);setenv('LANG',lang);
end
