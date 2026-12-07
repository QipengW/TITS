function out=B04_NativeHybridSearch(cfg,scenario,opt)
%B04_NATIVEHYBRIDSEARCH Toolbox Hybrid A* with the comparison vehicle body.
% Native planner uses circle approximation; returned poses are checked again
% against the exact polygon/line scene by the benchmark validator.
if nargin<3,opt=struct();end
if ~isfield(opt,'step'),opt.step=0.35;end
if ~isfield(opt,'cell'),opt.cell=0.08;end
if ~isfield(opt,'circles'),opt.circles=9;end
if ~isfield(opt,'maxSeconds'),opt.maxSeconds=60;end
t0=tic;
if exist('plannerHybridAStar','class')~=8 || exist('vehicleCostmap','class')~=8
    error('B04 requires Navigation Toolbox and Automated Driving Toolbox.');
end
mapWidth=scenario.bounds(2)-scenario.bounds(1);
mapHeight=scenario.bounds(4)-scenario.bounds(3);
cm=vehicleCostmap(mapWidth,mapHeight,0,'CellSize',opt.cell,...
    'MapLocation',[scenario.bounds(1),scenario.bounds(3)]);
points=zeros(0,2);
for k=1:size(scenario.obstacles,1)
    a=scenario.obstacles(k,1:2);b=scenario.obstacles(k,3:4);
    n=max(2,ceil(norm(b-a)/(opt.cell/3)));
    t=linspace(0,1,n)';points=[points;(1-t).*a+t.*b]; %#ok<AGROW>
end
% Costmap coordinates exactly on the outer edge may be outside its cells.
% Fill solid interiors as well as boundary cells, using identical coordinates.
boxes=CM_ClosedRectangles(scenario.obstacles);
for k=1:size(boxes,1)
 [xx,yy]=meshgrid(boxes(k,1):opt.cell/3:boxes(k,3),boxes(k,2):opt.cell/3:boxes(k,4));
 points=[points;xx(:),yy(:)]; %#ok<AGROW>
end
in=points(:,1)>scenario.bounds(1)+opt.cell/2 & ...
   points(:,1)<scenario.bounds(2)-opt.cell/2 & ...
   points(:,2)>scenario.bounds(3)+opt.cell/2 & ...
   points(:,2)<scenario.bounds(4)-opt.cell/2;
setCosts(cm,points(in,:),ones(sum(in),1));
vd=vehicleDimensions(cfg.vehicle.length,cfg.vehicle.width,1.5,...
    'Wheelbase',cfg.vehicle.L,'FrontOverhang',cfg.vehicle.LF,...
    'RearOverhang',cfg.vehicle.LB);
cm.CollisionChecker=inflationCollisionChecker(vd,opt.circles,...
    'InflationRadius',cfg.safe.minClearance);
space=stateSpaceSE2;
space.StateBounds=[scenario.bounds(1:2);scenario.bounds(3:4);-pi pi];
validator=validatorVehicleCostmap(space,'Map',cm,'ThetaIndex',3);
validator.ValidationDistance=opt.cell/2;
out.startMapValid=isStateValid(validator,scenario.qStart);
out.goalMapValid=isStateValid(validator,scenario.qGoal);
out.mapProbeCosts=getCosts(cm,[-1.8 0;0 0;1.8 0]);
out.path=[];out.success=false;out.solutionInfo=[];
if ~out.startMapValid || ~out.goalMapValid
    out.elapsed=toc(t0);return
end
planner=plannerHybridAStar(validator,'MotionPrimitiveLength',opt.step,...
    'MinTurningRadius',cfg.vehicle.Rmin,'NumMotionPrimitives',7,...
    'ForwardCost',1,'ReverseCost',1.15,'DirectionSwitchingCost',0.4,...
    'InterpolationDistance',opt.cell/2,'AnalyticExpansionInterval',2);
[navpath,dirs,info]=plan(planner,scenario.qStart,scenario.qGoal,'SearchMode','greedy');
out.solutionInfo=info;
if ~isempty(navpath.States)
    q=navpath.States;
    if numel(dirs)~=size(q,1)
        dirs=ones(size(q,1),1);
        dxy=diff(q(:,1:2));dirs(1:end-1)=sign(sum(dxy.*[cos(q(1:end-1,3)) sin(q(1:end-1,3))],2));
        dirs(end)=dirs(end-1);
    end
    dirs=sign(dirs(:));dirs(dirs==0)=1;
    out.path=[q dirs];out.success=true;
    out.mapFreePath=checkFree(cm,q);
    out.validatorFreePath=isStateValid(validator,q);
end
out.elapsed=toc(t0);
end
