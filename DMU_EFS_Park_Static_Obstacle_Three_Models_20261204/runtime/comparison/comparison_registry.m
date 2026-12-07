function R=comparison_registry()
%COMPARISON_REGISTRY Metadata for the 13 paper-derived comparison models.
R = struct('id',{},'functionName',{},'shortName',{},'paper',{},'year',{},'venue',{},'comparisonType',{},'coreMechanism',{});
R(1)=entry(1,'B01_DEFS_Park','DEFS-Park','A Dynamic Evolving Fuzzy System for Streaming Data Prediction',2024,'IEEE TFS','adapted module','Enhanced potential + local error rule generation; adaptive merge; rule quality; RLS');
R(2)=entry(2,'B02_LightweightOCP_GVG_IAA','GVG-IAA*-Tunnel-OCP','A Lightweight Optimal Trajectory Planning for Smart Summon in Highly Complex and Irregular Parking Lot Scenarios',2024,'IEEE TITS','adapted task','GVG/IAA* coarse route + collision-free tunnel + lightweight OCP');
R(3)=entry(3,'B03_AnytimePSRO','Anytime PSRO','An Anytime Trajectory Optimizer for Accurately Parking an Autonomous Vehicle in Tiny Spaces',2025,'paper PDF','direct','Differentiable/full-vehicle collision handling + trust region + anytime iterative refinement');
R(4)=entry(4,'B04_HybridA_NMPC','Hybrid A* + NMPC','Automatic parking trajectory planning in narrow spaces based on Hybrid A* and NMPC',2025,'Scientific Reports','direct','Hybrid A* coarse path + cubic speed profile + nonlinear MPC refinement');
R(5)=entry(5,'B05_mCMAES_SF','mCMA-ES-SF','Covariance matrix adaptation evolution strategy based on ensemble of mutations for parking navigation and maneuver of autonomous vehicles',2024,'ESWA','direct/adapted representation','Gaussian+Cauchy mutation ensemble + superiority-of-feasible constraint handling');
R(6)=entry(6,'B06_ATWS_BilevelCorridor','ATWS+Bilevel Corridor','Hierarchical Trajectory Planning Based on Adaptive Motion Primitives and Bilevel Corridor',2024,'IEEE TVT','adapted from general driving to parking','Adaptive primitive time/step windows + low/high risk bilevel corridor');
R(7)=entry(7,'B07_ImprovedRRT','Improved RRT','Improving rapidly-exploring random trees algorithm for automated parking in real-world scenarios',2024,'paper PDF','direct','Entry-configuration biased car-like RRT + out-of-slot maneuver + shortcut optimization');
R(8)=entry(8,'B08_CCDDE_IMCTAs','CCDDE-IMCTAs','Integration of multiple constraint-treating approaches for uncertain automatic parking path optimization utilizing competition and cooperation-driven differential evolution',2026,'EAAI','direct/adapted discretization','Competition/cooperation DE + four CTAs + sampled uncertain collision constraints');
R(9)=entry(9,'B09_MirroringParkingTarget','Mirroring Target','Mirroring the Parking Target: An Optimal-Control-Based Parking Motion Planner With Strengthened Parking Reliability and Faster Parking Completion',2024,'IEEE TITS','direct','Mirror-line decision + mirrored target + monodirectional planning + sign-reflected execution');
R(10)=entry(10,'B10_Multimodal_ArcRelax_NMPC','Arc-Transition+NMPC','Multimodal collaborative framework for complex parking scenarios: multimodal perception fusion, curvature-continuous trajectory planning and hierarchical robust tracking control',2026,'ESWA','planning/control part only','Arc-line-transition continuous-curvature planning + dynamic curvature compensation + NMPC');
R(11)=entry(11,'B11_MultiResolution_KDTree_IterOpt','MR-KDTree-IterOpt','Optimization-Based Automated Parking Trajectory Planning in Unstructured Environments With Efficient Obstacle Query',2025,'IEEE TITS','direct','Multi-resolution primitives + neighbor obstacle indexing + iterative trajectory optimization');
R(12)=entry(12,'B12_LimitedCorridor_Clothoid','Limited-Corridor Clothoid','Parking Planning Under Limited Parking Corridor Space',2023,'IEEE TITS','direct/adapted to common scenario','Corridor-width-dependent maneuver selection + target line + curvature-continuous transition');
R(13)=entry(13,'B13_TargetTree_HybridA','Target-Tree Hybrid A*','Trajectory Planning in Narrow Environments by Integrating Enhanced Target-Tree and Hybrid A* for Automated Parking Systems',2026,'IEEE TITS','direct','Improved Hybrid A* penalties + reverse target-tree + cubic smoothing + minimum-time node selection');
for i=[3 4 5 7 8 9 13]
    R(i).comparisonType='mechanism adaptation; development, not certified full reproduction';
end
R(4).functionName='B04_RevisedPlanner';
R(5).functionName='B05_RevisedPlanner';
R(8).functionName='B08_RevisedPlanner';
R(7).functionName='B07_RevisedPlanner';
R(3).functionName='B03_RevisedPlanner';
R(13).functionName='B13_RevisedPlanner';
R(9).functionName='B09_RevisedPlanner';
R(7).year=2025;
end
function s=entry(id,fn,sn,p,y,v,t,m)
s=struct('id',id,'functionName',fn,'shortName',sn,'paper',p,'year',y,'venue',v,'comparisonType',t,'coreMechanism',m);
end
