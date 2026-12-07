function clr = CM_ClearanceProfile(path,scenario,cfg)
path=CM_EnsurePath4(path,1);
clr=RP_BatchedClearance(path,scenario.obstacles,cfg);
end
