function xNorm = NormalizeRiskFeatures(features, cfg)
%NORMALIZERISKFEATURES  Robust normalization for DMU-EFS-Park inputs.
lo = cfg.efs.featureMin;
hi = cfg.efs.featureMax;
f = features;
% Log-normalize the long-tailed search complexity feature.
f(8) = log(1+f(8));
lo2 = lo; hi2 = hi;
lo2(8) = log(1+lo(8));
hi2(8) = log(1+hi(8));
xNorm = (f-lo2)./(hi2-lo2+cfg.efs.eps);
xNorm = min(max(xNorm,0),1);
end
