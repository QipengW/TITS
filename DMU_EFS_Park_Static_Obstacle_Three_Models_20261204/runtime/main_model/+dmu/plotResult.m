function fig=plotResult(result,sc,cfg)
fig=figure('Color','w','Name','DMU-EFS-Park validated result','Position',[80,80,1250,680]);
tiledlayout(2,2,'TileSpacing','compact');
nexttile([2,1]);hold on;axis equal;grid on;
for i=1:size(sc.obstacles,1)
    o=sc.obstacles(i,:);plot(o([1,3]),o([2,4]),'k-','LineWidth',1.8,'HandleVisibility','off');
end
plot(result.rawPath(:,1),result.rawPath(:,2),'--','Color',[.6,.6,.6],'DisplayName','Raw path');
plot(result.finalPath(:,1),result.finalPath(:,2),'b-','LineWidth',1.8,'DisplayName','Accepted path');
for j=unique(round(linspace(1,size(result.finalPath,1),16)))
    poly=dmu.vehiclePolygon(result.finalPath(j,1:3),cfg);
    patch(poly(:,1),poly(:,2),[.5,.75,1],'FaceAlpha',.10,'EdgeColor',[.4,.5,.6],'HandleVisibility','off');
end
if isfield(result.tracking,'samples')
    z=result.tracking.samples;plot(z(:,2),z(:,3),'r:','DisplayName','Closed-loop vehicle');
end
plot(sc.qStart(1),sc.qStart(2),'go','MarkerFaceColor','g','DisplayName','Start');
plot(sc.qGoal(1),sc.qGoal(2),'mp','MarkerFaceColor','m','DisplayName','Goal');
xlim([-10,10]);ylim([-6.3,sc.laneWidth+.3]);xlabel('x (m)');ylabel('y (m)');
title(sprintf('Body clearance %.3f m | gear shifts %d',result.metrics.minClearance,result.metrics.gearSwitches));
legend('Location','southoutside');
if isfield(result.trajectory,'samples')
    z=result.trajectory.samples;
    nexttile;plot(z(:,1),z(:,5),'LineWidth',1.3);hold on;plot(z(:,1),z(:,7),'LineWidth',1.1);
    grid on;xlabel('Time (s)');legend('Signed velocity (m/s)','Acceleration (m/s^2)');title('Per-gear timing and stops');
    nexttile;plot(z(:,1),z(:,6),'LineWidth',1.3);hold on;plot(z(:,1),atan(cfg.vehicle.wheelbase*z(:,6)),'LineWidth',1.1);
    grid on;xlabel('Time (s)');legend('Curvature (1/m)','Steering (rad)');title('Continuous body curvature');
end
end
