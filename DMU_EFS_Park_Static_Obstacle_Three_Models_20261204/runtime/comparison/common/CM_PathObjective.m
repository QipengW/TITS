function [J,viol,detail] = CM_PathObjective(path,scenario,cfg)
%CM_PATHOBJECTIVE Common path-quality objective and constraint violation.
path=CM_EnsurePath4(path,1); m=ComputePathMetrics(path,scenario,cfg);
if isempty(path), J=1e9; viol=1e6; detail=m; return; end
J=m.pathLength + 3*m.maxCurvature + 1.5*m.maxCurvatureRate + 0.5*m.gearSwitches;
viol=max(0,cfg.safe.minClearance-m.minClearance) + max(0,m.maxCurvature-1/cfg.vehicle.Rmin);
J=J+100*viol; detail=m;
end
