function [pathOut, info] = CurvatureRateLimiter(pathIn, params, cfg)
%CURVATURERATELIMITER  Mildly smooth the path if curvature-rate is too high.
pathOut = pathIn;
info.applied = false;
for iter = 1:4
    [kappa, eta] = localCurvature(pathOut);
    if max(abs(kappa)) <= params(7)+1e-6 && max(abs(eta)) <= params(6)+1e-6
        break;
    end
    info.applied = true;
    pathOut(2:end-1,1) = 0.25*pathOut(1:end-2,1) + 0.50*pathOut(2:end-1,1) + 0.25*pathOut(3:end,1);
    pathOut(2:end-1,2) = 0.25*pathOut(1:end-2,2) + 0.50*pathOut(2:end-1,2) + 0.25*pathOut(3:end,2);
    th = atan2([diff(pathOut(:,2)); pathOut(end,2)-pathOut(end-1,2)], [diff(pathOut(:,1)); pathOut(end,1)-pathOut(end-1,1)]);
    pathOut(:,3) = th;
end
[kappa, eta] = localCurvature(pathOut);
info.maxCurvature = max(abs(kappa));
info.maxCurvatureRate = max(abs(eta));
end

function [kappa, eta] = localCurvature(path)
x = path(:,1); y = path(:,2);
ds = [0; cumsum(hypot(diff(x),diff(y)))];
ds(ds==0) = eps;
dx = gradient(x, ds); dy = gradient(y, ds);
ddx = gradient(dx, ds); ddy = gradient(dy, ds);
kappa = (dx.*ddy - dy.*ddx) ./ max((dx.^2 + dy.^2).^(3/2), 1e-6);
eta = [0; diff(kappa)./max(diff(ds),1e-6)];
end
