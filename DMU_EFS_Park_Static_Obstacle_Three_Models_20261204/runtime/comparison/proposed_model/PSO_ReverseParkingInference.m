function pso = PSO_ReverseParkingInference(cfg, scenario)
%PSO_REVERSEPARKINGINFERENCE  Infer a terminal parking-in segment backward.

rng(CM_Seed(cfg,2));
B = cfg.pso.bounds;
D = size(B,1);
N = cfg.pso.numParticles;
X = B(:,1)' + rand(N,D).*(B(:,2)'-B(:,1)');
V = zeros(N,D);
pBest = X;
pBestCost = inf(N,1);
gBest = X(1,:);
gBestCost = inf;
gBestPath = [];
gBestBridge = [];

for it = 1:cfg.pso.maxIter
    for i = 1:N
        [cost, pathTerm, bridgePose] = localFitness(X(i,:), cfg, scenario);
        if cost < pBestCost(i)
            pBestCost(i) = cost;
            pBest(i,:) = X(i,:);
        end
        if cost < gBestCost
            gBestCost = cost;
            gBest = X(i,:);
            gBestPath = pathTerm;
            gBestBridge = bridgePose;
        end
    end
    r1 = rand(N,D); r2 = rand(N,D);
    V = cfg.pso.w*V + cfg.pso.c1*r1.*(pBest-X) + cfg.pso.c2*r2.*(gBest-X);
    X = X + V;
    X = max(X, B(:,1)');
    X = min(X, B(:,2)');
end

pso.success = ~isempty(gBestPath) && all(isfinite(gBestBridge));
pso.bestParticle = gBest;
pso.bestCost = gBestCost;
pso.bridgePose = gBestBridge;
pso.terminalPath = gBestPath;

if ~pso.success
    % Conservative fallback: straight reverse from the slot to the lane.
    warning('Reverse PSO failed. A conservative fallback terminal segment is used.');
    [pathTerm, bridgePose] = SimulateReverseParkingSegment(scenario.qGoal, [2.8, 5.0, 0.8, 0.5, -1], cfg);
    pso.bridgePose = bridgePose;
    pso.terminalPath = pathTerm;
end
end

function [cost, terminalPath, bridgePose] = localFitness(p, cfg, scenario)
[terminalPath, bridgePose] = SimulateReverseParkingSegment(scenario.qGoal, p, cfg);
ref = scenario.bridgeReference;
ePos = norm(bridgePose(1:2)-ref(1:2));
eHead = abs(WrapToPiLocal(bridgePose(3)-ref(3)));
clearances = zeros(size(terminalPath,1),1);
for k = 1:size(terminalPath,1)
    clearances(k) = ComputeVehicleClearance(terminalPath(k,1:3), scenario.obstacles, cfg);
end
minClr = min(clearances);
segLen = sum(abs(terminalPath(:,4)));
riskPenalty = 20*max(0, cfg.safe.minClearance-minClr)^2 + 6*exp(-max(minClr,0)/cfg.safe.riskDistance);
headingPenalty = 2.5*eHead;
positionPenalty = 2.0*ePos;
lengthPenalty = 0.05*segLen;
cost = positionPenalty + headingPenalty + lengthPenalty + riskPenalty;
if any(clearances < 0.02)
    cost = cost + 1000;
end
end
