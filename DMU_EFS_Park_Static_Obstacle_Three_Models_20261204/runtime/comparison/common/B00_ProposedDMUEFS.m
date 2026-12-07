function result=B00_ProposedDMUEFS(cfg,scenario)
%B00_PROPOSEDDMUEFS Wrapper around the user's current proposed model.
efs=EFS_InitParkingRules(cfg);[result,~]=RunOneScenario_DMU_EFS_Park(cfg,scenario,efs,'dmu');result.method='Proposed DMU-EFS-Park';
end
