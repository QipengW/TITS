function info = EFS_RuleActivation(efs, x, cfg)
%EFS_RULEACTIVATION  Multivariate Gaussian membership and density novelty.
L = numel(efs.rules);
psi = zeros(L,1);
for l = 1:L
    c = efs.rules(l).center(:);
    S = efs.rules(l).cov + cfg.efs.covMin*eye(numel(x));
    d = x(:)-c;
    psi(l) = exp(-0.5*d'*(S\d));
end
omega = psi/(sum(psi)+cfg.efs.eps);
[bestPsi,bestIdx] = max(psi);
% Density novelty: large when the sample is far from all rule centers.
d2min = inf;
for l = 1:L
    d2min = min(d2min, sum((x(:)'-efs.rules(l).center).^2));
end
novelty = 1 - exp(-d2min/(cfg.efs.cov0+cfg.efs.eps));
info.psi = psi;
info.omega = omega;
info.bestPsi = bestPsi;
info.bestIdx = bestIdx;
info.novelty = novelty;
end
