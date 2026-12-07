function result=B10_Multimodal_ArcRelax_NMPC(cfg,scenario)
%B10_MULTIMODAL_ARCRELAX_NMPC Planning/control part of ESWA 2026 framework.
% Perception is held identical for fair planner comparison. The reproduced
% planner chooses one-shot or adjustment parking, generates a continuous-
% curvature arc/line/transition surrogate, applies dynamic curvature
% compensation, and refines it using the same NMPC-style tracker.
t0=tic;entry=scenario.bridgeReference;
if scenario.laneWidth>=5.4
    poses=[scenario.qStart;entry;scenario.qGoal];dirs=[1;-1];strategy='one-shot reverse';
elseif scenario.laneWidth>=4.7
    a=[entry(1)+1.2,entry(2)+0.55,deg2rad(-10)];poses=[scenario.qStart;a;entry;scenario.qGoal];dirs=[1;-1;-1];strategy='forward adjustment + reverse';
else
    a=[entry(1)+1.6,entry(2)+0.65,deg2rad(-8)];b=[entry(1)-0.7,entry(2)+0.15,deg2rad(18)];poses=[scenario.qStart;a;b;entry;scenario.qGoal];dirs=[1;-1;1;-1];strategy='multiple adjustment';
end
geo=CM_HermiteParkingPath(poses,130,dirs);
% Dynamic curvature compensation: repeat mild second-difference smoothing
% until curvature-rate stops improving or safety would deteriorate.
best=geo;bm=ComputePathMetrics(best,scenario,cfg);
for k=1:5
  cand=CM_ProjectedSmooth(best,scenario,cfg,struct('iterations',24,'lambda',0.18,'refWeight',0.10,'margin',0.02,'maxMove',0.03));cm=ComputePathMetrics(cand,scenario,cfg);
  if cm.maxCurvatureRate<=bm.maxCurvatureRate*1.02 && cm.minClearance>=min(0,bm.minClearance),best=cand;bm=cm;else,break;end
end
refined=CM_NMPCRefine(best,scenario,cfg,struct('H',6,'dt',0.14,'speed',0.65,'steerGrid',9));refined(1,1:3)=scenario.qStart;refined(end,1:3)=scenario.qGoal;
extra=struct('strategy',strategy,'geometricPath',geo,'curvatureCompensatedPath',best,'perceptionMode','shared ground-truth map for fair planning comparison');
result=CM_FinalizeResult('B10-Arc-Line-Transition + Curvature Compensation + NMPC',refined,scenario,cfg,extra,toc(t0));
end
