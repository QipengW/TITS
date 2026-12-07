function T=B13_scan_terminal(scenarioName)
% Diagnostic sweep for safe inverse-time terminal maneuvers.
if nargin<1, scenarioName='narrow_perpendicular'; end
setup_paths();cfg=InitParkingConfig();sc=CreateParkingScenario(scenarioName,cfg);
ds=[2.5 3.0 3.5 4.0 4.5 5.0];
rs=[3.65 4.0 4.5 5.0 5.5 6.0];
as=[0.8 1.0 1.2 1.4 1.6 1.8];
rows=zeros(numel(ds)*numel(rs)*numel(as),9); n=0;
for d=ds
 for R=rs
  for ang=as
   q=sc.qGoal;cl=ComputeVehicleClearance(q,sc.obstacles,cfg);p=q;
   step=0.08;n1=ceil(d/step);
   for k=1:n1
    q=VehicleKinematicStep(q,d/n1,0,cfg.vehicle.L);
    cl=min(cl,ComputeVehicleClearance(q,sc.obstacles,cfg));p(end+1,:)=q; %#ok<AGROW>
   end
   arc=R*ang;n2=ceil(arc/step);steer=-atan(cfg.vehicle.L/R);
   for k=1:n2
    q=VehicleKinematicStep(q,arc/n2,steer,cfg.vehicle.L);
    cl=min(cl,ComputeVehicleClearance(q,sc.obstacles,cfg));p(end+1,:)=q; %#ok<AGROW>
   end
   n=n+1;rows(n,:)=[d R ang q cl min(p(:,2)) max(p(:,2))];
  end
 end
end
T=array2table(rows,'VariableNames',{'straight','radius','angle','x','y','theta','minClearance','minY','maxY'});
end
