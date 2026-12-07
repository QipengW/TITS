function hybrid = RiskAwareHybridAStar(cfg, scenario, qStart, qGoal)
%RISKAWAREHYBRIDASTAR  Lightweight risk-aware Hybrid A* connection planner.

nodes = struct('q',{},'g',{},'parent',{},'D',{},'delta',{});
nodes(1).q = qStart; nodes(1).g = 0; nodes(1).parent = 0; nodes(1).D = 0; nodes(1).delta = 0;
openIdx = 1;
closed = containers.Map('KeyType','char','ValueType','logical');
expanded = 0;
goalIdx = 0;

while ~isempty(openIdx) && expanded < cfg.hybrid.maxIter
    fvals = zeros(numel(openIdx),1);
    for k = 1:numel(openIdx)
        idx = openIdx(k);
        fvals(k) = nodes(idx).g + cfg.hybrid.wHeur*localHeuristic(nodes(idx).q, qGoal);
    end
    [~,bestLocal] = min(fvals);
    curIdx = openIdx(bestLocal);
    openIdx(bestLocal) = [];
    qCur = nodes(curIdx).q;
    key = localKey(qCur, cfg, scenario);
    if isKey(closed,key)
        continue;
    end
    closed(key) = true;
    expanded = expanded + 1;

    if norm(qCur(1:2)-qGoal(1:2)) < cfg.hybrid.goalTol && abs(WrapToPiLocal(qCur(3)-qGoal(3))) < cfg.hybrid.headingTol
        goalIdx = curIdx;
        break;
    end

    prevDir = sign(nodes(curIdx).D);

    for dsgn = cfg.hybrid.dirSamples
        for delta = cfg.hybrid.steerSamples
            D = dsgn * cfg.hybrid.step;
            qNew = VehicleKinematicStep(qCur, D, delta, cfg.vehicle.L);
            if qNew(1) < scenario.bounds(1) || qNew(1) > scenario.bounds(2) || qNew(2) < scenario.bounds(3) || qNew(2) > scenario.bounds(4)
                continue;
            end
            clr = ComputeVehicleClearance(qNew, scenario.obstacles, cfg);
            if clr < cfg.safe.minClearance
                continue;
            end
            keyNew = localKey(qNew, cfg, scenario);
            if isKey(closed,keyNew)
                continue;
            end
            risk = cfg.hybrid.wRisk * exp(-clr/cfg.safe.riskDistance) * abs(D);
            steerCost = cfg.hybrid.wSteer * abs(delta/cfg.vehicle.deltaMax);
            gearCost = cfg.hybrid.wGear * double(prevDir ~= 0 && dsgn ~= prevDir);
            newG = nodes(curIdx).g + cfg.hybrid.wDist*abs(D) + steerCost + gearCost + risk;
            newNode.q = qNew; newNode.g = newG; newNode.parent = curIdx; newNode.D = D; newNode.delta = delta;
            nodes(end+1) = newNode; %#ok<AGROW>
            openIdx(end+1) = numel(nodes); %#ok<AGROW>
        end
    end
end

if goalIdx > 0
    path = ReconstructPath(nodes, goalIdx);
    success = true;
else
    warning('Hybrid A* failed. A geometric fallback connection is returned and marked unsafe.');
    path = localFallbackPath(qStart, qGoal, cfg);
    success = false;
end
hybrid.path = path;
hybrid.success = success;
hybrid.expandedNodes = expanded;
hybrid.nodes = nodes;
end

function h = localHeuristic(q, qGoal)
h = norm(q(1:2)-qGoal(1:2)) + 0.4*abs(WrapToPiLocal(q(3)-qGoal(3)));
end

function key = localKey(q, cfg, scenario)
ix = round((q(1)-scenario.bounds(1))/cfg.hybrid.xyResolution);
iy = round((q(2)-scenario.bounds(3))/cfg.hybrid.xyResolution);
it = round(WrapToPiLocal(q(3)+pi)/cfg.hybrid.thetaResolution);
key = sprintf('%d_%d_%d', ix, iy, it);
end

function path = localFallbackPath(qStart, qGoal, cfg)
N = 80;
t = linspace(0,1,N)';
x = (1-t).*qStart(1) + t.*qGoal(1);
y = (1-t).*qStart(2) + t.*qGoal(2) + 0.4*sin(pi*t);
th = atan2([diff(y); y(end)-y(end-1)], [diff(x); x(end)-x(end-1)]);
D = [hypot(diff(x),diff(y)); 0];
D(D==0) = cfg.hybrid.step;
path = [x,y,th,D];
end
