function [pathOut, qp] = TrajectorySmoothing_DynamicCorridorQP(rawPath, params, scenario, cfg)
%TRAJECTORYSMOOTHING_DYNAMICCORRIDORQP  QP smoothing with safety retries.
Nraw = size(rawPath,1);
if Nraw < 5
    pathOut = rawPath;
    qp.feasible = false; qp.trials = 0; qp.minClearance = 0;
    return;
end
% Resample for better numerical behavior.
s = [0; cumsum(hypot(diff(rawPath(:,1)), diff(rawPath(:,2))))];
sq = linspace(0,s(end),min(cfg.qp.numInterp,max(30,Nraw)))';
x0 = interp1(s, rawPath(:,1), sq, 'pchip');
y0 = interp1(s, rawPath(:,2), sq, 'pchip');
th0 = atan2([diff(y0); y0(end)-y0(end-1)], [diff(x0); x0(end)-x0(end-1)]);
D0 = [hypot(diff(x0),diff(y0)); 0];
D0(end) = D0(max(end-1,1));
path0 = [x0,y0,th0,D0];
N = size(path0,1);
z0 = [x0; y0];

pathBest = path0;
qp.feasible = false;
qp.trials = 0;
qp.minClearance = -inf;

for trial = 1:cfg.qp.maxTrials
    safetyMargin = min(cfg.param.max(5), params(5) + 0.04*(trial-1));
    [A,b,Aeq,beq] = localCorridorConstraints(path0, scenario, cfg, safetyMargin);
    [H,f] = localObjective(N, z0, params);
    z = [];
    if exist('quadprog','file') == 2
        try
            opts = optimoptions('quadprog','Display','off','Algorithm','interior-point-convex');
            z = quadprog(H,f,A,b,Aeq,beq,[],[],[],opts);
        catch
            z = [];
        end
    end
    if isempty(z)
        z = localMovingAverageFallback(z0, N, trial);
        % Enforce endpoints.
        z(1) = z0(1); z(N) = z0(N); z(N+1) = z0(N+1); z(2*N) = z0(2*N);
    end
    x = z(1:N); y = z(N+1:end);
    th = atan2([diff(y); y(end)-y(end-1)], [diff(x); x(end)-x(end-1)]);
    D = [hypot(diff(x),diff(y)); 0]; D(end) = D(max(end-1,1));
    cand = [x,y,th,D];
    m = ComputePathMetrics(cand, scenario, cfg);
    qp.trials = trial;
    qp.minClearance = m.minClearance;
    pathBest = cand;
    if m.minClearance >= cfg.safe.minClearance && m.maxCurvature <= params(7) + 1e-6 && m.maxCurvatureRate <= params(6) + 1e-6
        qp.feasible = true;
        break;
    end
end
pathOut = pathBest;
end

function [H,f] = localObjective(N, z0, params)
wRef = params(2); wSmooth = params(3); wJerk = params(4);
I = speye(N);
D2 = BuildDifferenceMatrix(N,2);
D3 = BuildDifferenceMatrix(N,3);
Q1 = blkdiag(I,I);
Q2 = blkdiag(D2,D2);
Q3 = blkdiag(D3,D3);
H = 2*(wRef*Q1 + wSmooth*(Q2'*Q2) + wJerk*(Q3'*Q3)) + 1e-8*speye(2*N);
f = -2*wRef*z0;
end

function [A,b,Aeq,beq] = localCorridorConstraints(path0, scenario, cfg, safetyMargin)
N = size(path0,1);
A = zeros(2*N,2*N); b = zeros(2*N,1);
for i = 1:N
    q = path0(i,1:3);
    clr = ComputeVehicleClearance(q, scenario.obstacles, cfg);
    width = min(max(cfg.qp.gamma*clr - safetyMargin, cfg.qp.bMin), cfg.qp.bMax);
    n = [-sin(q(3)); cos(q(3))];
    row = zeros(1,2*N);
    row(i) = n(1); row(N+i) = n(2);
    centerProj = n(1)*q(1) + n(2)*q(2);
    A(2*i-1,:) = row;      b(2*i-1) = centerProj + width;
    A(2*i,:)   = -row;     b(2*i)   = -centerProj + width;
end
% Fix endpoints.
Aeq = zeros(4,2*N); beq = zeros(4,1);
Aeq(1,1)=1;        beq(1)=path0(1,1);
Aeq(2,N)=1;        beq(2)=path0(end,1);
Aeq(3,N+1)=1;      beq(3)=path0(1,2);
Aeq(4,2*N)=1;      beq(4)=path0(end,2);
end

function z = localMovingAverageFallback(z0, N, trial)
x = z0(1:N); y = z0(N+1:end);
win = min(2*trial+3, max(3, 2*floor(N/10)+1));
x = movmean(x, win); y = movmean(y, win);
z = [x;y];
end
