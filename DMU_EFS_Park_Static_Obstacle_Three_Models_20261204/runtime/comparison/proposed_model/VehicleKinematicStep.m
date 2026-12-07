function qNext = VehicleKinematicStep(q, D, delta, L)
%VEHICLEKINEMATICSTEP Exact constant-curvature rear-axle bicycle integration.
% Shared numerical correction: do not use a large Euler chord as a curve.
k=tan(delta)/L;heading=q(3)+D*k;
if abs(k)<1e-12
    xy=q(1:2)+D*[cos(q(3)),sin(q(3))];
else
    xy=q(1:2)+[(sin(heading)-sin(q(3)))/k,(-cos(heading)+cos(q(3)))/k];
end
qNext=[xy,WrapToPiLocal(heading)];
end
