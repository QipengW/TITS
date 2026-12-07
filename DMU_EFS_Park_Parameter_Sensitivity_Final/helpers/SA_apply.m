function cfg=SA_apply(cfg,parameter,value)
switch char(parameter)
 case 'particles',cfg.pso.numParticles=value;
 case 'iterations',cfg.pso.maxIter=value;
 case 'temperature',cfg.efs.temperature=value;
 case 'supervisor',cfg.supervisor.gain=value;
 case {'smooth','highorder'}
  [~,m]=dmu.efsParameterPolicy([],cfg,0);v=m.defaults;
  if strcmp(parameter,'smooth'),v(3)=value;else,v(4)=value;end
  cfg.param.default=v;
 case 'novelty',cfg.efs.noveltyNew=value;
 case 'density',cfg.efs.covariance=value;
 case 'utility',cfg.efs.utilityWeight=value;
 case 'rules',cfg.efs.maxRules=value;
 case 'default'
 otherwise,error('Unknown tested parameter');
end
end
