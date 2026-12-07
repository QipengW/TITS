function costmap_geometry_selftest
% Execute the exact occupancy-construction prefix, with no planner dispatch.
root=fileparts(fileparts(mfilename('fullpath')));addpath(fullfile(root,'runtime','comparison'));setup_paths();
source=fullfile(root,'runtime','comparison','baselines','B04','B04_NativeHybridSearch.m');
old=fullfile(fileparts(root),'DMU_EFS_Park_Stage2_PreRun_20261204','runtime','comparison','baselines','B04','B04_NativeHybridSearch.m');
folder=fullfile(root,'selftest','costmap_probe');if ~isfolder(folder),mkdir(folder);end
for j=1:2
 if j==1,path=source;name='new_occupancy_probe';else,path=old;name='old_occupancy_probe';end
 s=fileread(path);cut=strfind(s,'planner=plannerHybridAStar');assert(numel(cut)==1);s=[s(1:cut-1) newline 'end' newline];s=strrep(s,'B04_NativeHybridSearch(cfg,scenario,opt)',[name '(cfg,scenario,opt)']);s=strrep(s,'out.startMapValid=', ['out.probeRearCellCost=getCosts(cm,scenario.qStart(1:2));' newline 'out.startMapValid=']);fid=fopen(fullfile(folder,[name '.m']),'w');fprintf(fid,'%s',s);fclose(fid);
end
addpath(folder);cfg=InitParkingConfig();maps=jsondecode(fileread(fullfile(root,'protocol','Active_Maps.json')));historical=0;filled=0;
for k=1:numel(maps)
 m=maps(k);sc=struct('obstacles',m.obstacles,'bounds',m.bounds(:)','qStart',m.qStart(:)','qGoal',m.qGoal(:)');
 if ismember(m.Map,{'S0','S1','S2'})
  a=new_occupancy_probe(cfg,sc);b=old_occupancy_probe(cfg,sc);
  assert(a.startMapValid==b.startMapValid&&a.goalMapValid==b.goalMapValid&&isequal(a.mapProbeCosts,b.mapProbeCosts));historical=historical+1;
 else
  box=m.NewRectangles;sc.qStart=[mean(box(1,[1,3])),mean(box(1,[2,4])),0];a=new_occupancy_probe(cfg,sc);assert(~a.startMapValid&&a.probeRearCellCost==1);filled=filled+1;
 end
end
sc=struct('obstacles',[-6,-5,6,-5;6,-5,6,5;6,5,-6,5;-6,5,-6,-5],'bounds',[-15,15,-8,8],'qStart',[0,0,0],'qGoal',[9,2,0]);
a=new_occupancy_probe(cfg,sc);b=old_occupancy_probe(cfg,sc);assert(~a.startMapValid&&b.startMapValid,'Stage2:InteriorCostmapRepairNotDemonstrated');assert(all(a.mapProbeCosts==1)&&a.probeRearCellCost==1&&b.probeRearCellCost==0);
qa=struct('Passed',true,'PlannerCalls',0,'OldMapRegressions',historical,'FrozenRectangleInteriors',filled,'FullyContainedBodyOldMissReproduced',true,'FullyContainedBodyNewDetected',true,'ExactConstructionPrefixUsed',true);
fid=fopen(fullfile(root,'selftest','Costmap_Geometry_QA.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(qa));fclose(fid);fprintf('COSTMAP_GEOMETRY_PASS old_maps=%d filled_maps=%d planner_calls=0\n',historical,filled);
end
