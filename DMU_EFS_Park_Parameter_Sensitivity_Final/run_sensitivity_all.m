function run_sensitivity_all()
root=fileparts(mfilename('fullpath'));diary(fullfile(root,'logs','matlab_experiments.log'));cleanup=onCleanup(@()diary('off'));
[cfg,p,scan]=sensitivity_config();assert(exist('quadprog','file')==2,'Optimization Toolbox quadprog required');
assert(cfg.safe.clearance==.15&&cfg.safe.planningReserve==.02&&~cfg.search.cacheEnabled);
SA_write_json(fullfile(root,'audit','environment.json'),struct('matlab',version,'computer',computer,'quadprog',which('quadprog'),'config',cfg,'protocol',p,'expectedOAT',225,'expectedStream',510));
fprintf('BEGIN_PAIRED_SENSITIVITY %s\n',datestr(now,30));
run_parameter_sensitivity();run_efs_sensitivity_stream();
fprintf('ALL_EXPERIMENTS_COMPLETED %s\n',datestr(now,30));
end
