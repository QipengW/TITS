function sc = scenario(name,cfg,overrides)
%SCENARIO Static line-obstacle maps; slot remains open at y=0.
if nargin<1||isempty(name),name='narrow_perpendicular';end
if nargin<2||isempty(cfg),cfg=dmu.config();end
if nargin<3,overrides=struct();end
lane=4.5; slot=2.5; depth=6;
if strcmpi(name,'wide'),lane=6.2;end
if strcmpi(name,'tight_perpendicular'),lane=4.3;end
if isfield(overrides,'laneWidth'),lane=overrides.laneWidth;end
if isfield(overrides,'slotWidth'),slot=overrides.slotWidth;end
sc.name=name;sc.laneWidth=lane;sc.slotWidth=slot;sc.slotLength=depth;
sc.bounds=[-12,12,-depth,lane];
sc.qStart=[-7.5,lane/2,0];
% Rear axle and heading: reverse into the slot, nose faces the entrance.
sc.qGoal=[0,-depth+cfg.vehicle.rear+.30,pi/2];
sc.obstacles=[-12,lane,12,lane;-12,0,-slot/2,0;slot/2,0,12,0;...
    -slot/2,0,-slot/2,-depth;slot/2,0,slot/2,-depth;-slot/2,-depth,slot/2,-depth];
extra=zeros(0,4);
switch lower(name)
    case {'narrow_perpendicular','tight_perpendicular','wide'}
    case 'irregular_obstacles'
        extra=[-5.2,.20,-4.4,.32;7.2,3.5,8.0,3.9];
    case 'cluttered_entry'
        extra=[-3.0,.10,-2.0,.10;6.8,.25,7.6,.45];
    case 'asymmetric_left'
        extra=[-4.8,.25,-3.5,.25];
    case 'asymmetric_right'
        extra=[6.7,lane-.25,8.0,lane-.25];
    otherwise
        error('dmu:scenario','Unknown scenario: %s',name);
end
if isfield(overrides,'obstacleOffset')&&~isempty(extra)
    extra=extra+repmat(overrides.obstacleOffset(:)',1,2);
end
sc.obstacles=[sc.obstacles;extra];
if isfield(overrides,'startOffset'),sc.qStart=sc.qStart+overrides.startOffset;end
if isfield(overrides,'qStart'),sc.qStart=overrides.qStart;end
if isfield(overrides,'qGoal'),sc.qGoal=overrides.qGoal;end
end
