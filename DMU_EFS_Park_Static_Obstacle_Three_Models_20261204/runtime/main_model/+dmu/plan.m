function [path,info]=plan(sc,cfg,params,options)
%PLAN All methods share identical physical checks and vehicle geometry.
info=struct('success',false,'expandedNodes',0,'reason','','terminal',struct());path=[];
if strcmpi(options.method,'reverse_ha_nmpc'),options.method='reverse_ha';end
if strcmpi(options.method,'ha') || ~options.usePSO && ~any(strcmpi(options.method,{'reverse_ha','target_tree'}))
    [path,s]=dmu.search(sc.qStart,sc.qGoal,sc,cfg,params,false);
    info.success=s.success;info.expandedNodes=s.expandedNodes;info.reason=s.reason;return;
end
if strcmpi(options.method,'reverse_ha')
    [back,s]=dmu.search(sc.qGoal,sc.qStart,sc,cfg,params,false);
    if ~isempty(back),path=dmu.reversePath(back);end
    info.success=s.success;info.expandedNodes=s.expandedNodes;info.reason=s.reason;return;
end
[term,ps]=dmu.terminal(sc,cfg,params,options.usePSO && ~strcmpi(options.method,'target_tree'));
info.terminal=ps;info.expandedNodes=ps.expandedNodes;
if ~ps.success,info.reason=ps.reason;return;end
[connection,s]=dmu.search(sc.qStart,term(1,1:3),sc,cfg,params,false);
info.expandedNodes=info.expandedNodes+s.expandedNodes;
if ~s.success,info.reason=s.reason;return;end
path=dmu.join(connection,term);
[info.success,check]=dmu.validate(path,sc,cfg,params);
if ~info.success,info.reason=strjoin(check.reasons,', ');end
end
