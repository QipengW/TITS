function PlotParkingResult(result, scenario, cfg)
%PLOTPARKINGRESULT  Plot the final DMU-EFS-Park planning result.
figure('Color','w','Name','DMU-EFS-Park result');
subplot(1,2,1); hold on; axis equal; grid on;
title('DMU-EFS-Park automated parking'); xlabel('x / m'); ylabel('y / m');
for i = 1:size(scenario.obstacles,1)
    o = scenario.obstacles(i,:);
    plot(o([1,3]), o([2,4]), 'k-', 'LineWidth', 2.0);
end
plot(result.rawPath(:,1), result.rawPath(:,2), '--', 'LineWidth', 1.0);
plot(result.finalPath(:,1), result.finalPath(:,2), '-', 'LineWidth', 2.0);
plot(scenario.qStart(1), scenario.qStart(2), 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot(result.pso.bridgePose(1), result.pso.bridgePose(2), 'p', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
plot(scenario.qGoal(1), scenario.qGoal(2), 'p', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
for k = 1:cfg.plot.vehicleEvery:size(result.finalPath,1)
    poly = VehiclePolygon(result.finalPath(k,1:3), cfg);
    patch(poly(:,1), poly(:,2), [0.7,0.8,1.0], 'FaceAlpha',0.16, 'EdgeColor',[0.1,0.2,0.6]);
end
legend('Obstacles','Raw path','Optimized path','Initial pose','Bridge pose','Target pose','Location','bestoutside');

subplot(1,2,2); hold on; grid on;
traj = result.trajectory;
plot(traj(:,1), traj(:,5), 'LineWidth', 1.8);
plot(traj(:,1), traj(:,6), 'LineWidth', 1.8);
plot(traj(:,1), traj(:,7), 'LineWidth', 1.8);
xlabel('time / s'); title('Executable trajectory signals');
legend('velocity v(t)','curvature \kappa(t)','acceleration a(t)','Location','best');
end
