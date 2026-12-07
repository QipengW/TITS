function manifest=SA_manifest(root,design)
files=[dir(fullfile(root,'main_model','**','*.m'));dir(fullfile(root,'helpers','*.m'));dir(fullfile(root,'*.m'));dir(fullfile(root,'parameter_scan.json'))];
entries=struct('file',{},'sha256',{});
for i=1:numel(files)
 f=fullfile(files(i).folder,files(i).name);rel=erase(f,[root filesep]);
 % Plot/statistic drivers may be added after planning starts. Only experiment
 % entrypoints, physical code, helpers and frozen scan are part of this gate.
 if startsWith(rel,['main_model' filesep])||startsWith(rel,['helpers' filesep])||ismember(files(i).name,{'sensitivity_config.m','run_parameter_sensitivity.m','run_efs_sensitivity_stream.m','parameter_scan.json'})
  entries(end+1)=struct('file',rel,'sha256',SA_hash(f)); %#ok<AGROW>
 end
end
file=fullfile(root,'runs',design,'manifest.json');
if isfile(file)
 manifest=jsondecode(fileread(file));
 assert(isequal({entries.file}',{manifest.source.file}'),'Source file list differs; use a new batch directory');
 assert(isequal({entries.sha256}',{manifest.source.sha256}'),'Source changed; resume refused');
else
 if ~isfolder(fileparts(file)),mkdir(fileparts(file));end
 [cfg,p,scan]=sensitivity_config();
 manifest=struct('design',design,'created',datestr(now,30),'matlab',version,'computer',computer,'source',entries,'protocol',p,'configuration',cfg,'scan',scan,'historicalResultsReused',false);
 SA_write_json(file,manifest);environment=ver;save(fullfile(root,'runs',design,'environment.mat'),'environment');
end
end
