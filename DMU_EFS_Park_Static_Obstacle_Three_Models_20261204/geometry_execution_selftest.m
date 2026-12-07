function geometry_execution_selftest
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'runtime','comparison'));setup_paths();addpath(fullfile(root,'runtime','main_model'));
c=InitParkingConfig();v=dmu.config();
boxes=[-10,-10,10,10;-.2,-.2,.2,.2;3,-1,4,1];
poses=[0,0,0;0,0,pi/3;10,0,0;20,0,0;0,1,pi/4];checks=0;
for k=1:size(boxes,1)
 b=boxes(k,:);e=[b(1),b(2),b(3),b(2);b(3),b(2),b(3),b(4);b(3),b(4),b(1),b(4);b(1),b(4),b(1),b(2)];
 assert(isequal(CM_ClosedRectangles(e),b));
 for j=1:size(poses,1)
  q=poses(j,:);sc=struct('obstacles',e);a=dmu.clearance(q,sc,v);d=ComputeVehicleClearance(q,e,c);f=RP_BatchedClearance(q,e,c);
  assert(abs(a-d)<1e-9&&abs(a-f)<1e-9,'Stage2:CollisionKernelMismatch');
  p=dmu.vehiclePolygon(q,v);overlap=sat(p,b);assert((a==0)==overlap,'Stage2:SolidRectangleMismatch');checks=checks+1;
 end
end
maps=jsondecode(fileread(fullfile(root,'protocol','Active_Maps.json')));regression=0;
oldroot=fullfile(fileparts(root),'DMU_EFS_Park_Stage2_PreRun_20261204');
refdir=fullfile(root,'selftest','geometry_reference');if ~isfolder(refdir),mkdir(refdir);end
names={'clearance','ComputeVehicleClearance','RP_BatchedClearance'};
sources={fullfile(oldroot,'runtime','main_model','+dmu','clearance.m'),fullfile(oldroot,'runtime','comparison','proposed_model','ComputeVehicleClearance.m'),fullfile(oldroot,'runtime','comparison','common','RP_BatchedClearance.m')};
for j=1:3,s=fileread(sources{j});s=strrep(s,[names{j} '('],['reference_' names{j} '(']);fid=fopen(fullfile(refdir,['reference_' names{j} '.m']),'w');fprintf(fid,'%s',s);fclose(fid);end
addpath(refdir);rng(20261204,'twister');
for k=1:numel(maps)
 b=CM_ClosedRectangles(maps(k).obstacles);assert(isequal(size(b),size(maps(k).NewRectangles))||isempty(b)&&isempty(maps(k).NewRectangles));
 if ~isempty(b),assert(max(abs(b-maps(k).NewRectangles),[],'all')<1e-12);end
 if ismember(maps(k).Map,{'S0','S1','S2'})
  sc=maps(k);poses=[-10+20*rand(40,1),-5+10*rand(40,1),-pi+2*pi*rand(40,1)];
  for j=1:size(poses,1)
   q=poses(j,:);assert(abs(dmu.clearance(q,sc,v)-reference_clearance(q,sc,v))<1e-10);
   assert(abs(ComputeVehicleClearance(q,sc.obstacles,c)-reference_ComputeVehicleClearance(q,sc.obstacles,c))<1e-10);
  end
  assert(max(abs(RP_BatchedClearance(poses,sc.obstacles,c)-reference_RP_BatchedClearance(poses,sc.obstacles,c)))<1e-10);regression=regression+size(poses,1)*3;
 end
end
qa=struct('Passed',true,'SyntheticBodyChecks',checks,'FrozenMapsChecked',numel(maps),'PlannerCalls',0,'Method','Full-body segment intersection plus filled-box containment; independently compared with SAT');
qa.HistoricalSegmentRegressionChecks=regression;qa.HistoricalMaps={'S0','S1','S2'};
fid=fopen(fullfile(root,'selftest','Execution_Geometry_QA.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(qa));fclose(fid);fprintf('SOLID_GEOMETRY_PASS checks=%d maps=%d planner_calls=0\n',checks,numel(maps));
end
function yes=sat(p,b)
z=[b(1),b(2);b(3),b(2);b(3),b(4);b(1),b(4)];edges=diff([p;p(1,:)]);axes=[1,0;0,1;-edges(:,2),edges(:,1)];yes=true;
for k=1:size(axes,1),a=p*axes(k,:)';c=z*axes(k,:)';if max(a)<min(c)-1e-12||max(c)<min(a)-1e-12,yes=false;return;end;end
end
