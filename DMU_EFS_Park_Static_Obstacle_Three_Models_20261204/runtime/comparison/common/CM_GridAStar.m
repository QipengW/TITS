function path = CM_GridAStar(qStart,qGoal,scenario,cfg,opt)
%CM_GRIDASTAR 2-D clearance-aware A* with adaptive heuristic weighting.
% Used for the GVG/IAA*-style smart-summon baseline. The medial-axis
% preference is approximated by penalizing low-clearance cells.
if nargin<5, opt=struct(); end
opt=def(opt,'res',0.25,'clearanceWeight',0.55,'margin',0.12,'adaptive',true,'maxExpand',80000);
xv=scenario.bounds(1):opt.res:scenario.bounds(2); yv=scenario.bounds(3):opt.res:scenario.bounds(4);
nx=numel(xv); ny=numel(yv);
start=[nearest(xv,qStart(1)), nearest(yv,qStart(2))]; goal=[nearest(xv,qGoal(1)), nearest(yv,qGoal(2))];
G=inf(nx,ny); F=inf(nx,ny); parent=zeros(nx,ny,2,'int32'); closed=false(nx,ny); open=false(nx,ny);
G(start(1),start(2))=0; F(start(1),start(2))=heur(start,goal,opt.res); open(start(1),start(2))=true;
mov=[-1 -1;-1 0;-1 1;0 -1;0 1;1 -1;1 0;1 1]; expanded=0;
while any(open(:)) && expanded<opt.maxExpand
    tmp=F; tmp(~open)=inf; [~,lin]=min(tmp(:)); [ix,iy]=ind2sub([nx,ny],lin); open(ix,iy)=false;
    if closed(ix,iy), continue; end; closed(ix,iy)=true; expanded=expanded+1;
    if ix==goal(1) && iy==goal(2), break; end
    for k=1:8
        jx=ix+mov(k,1); jy=iy+mov(k,2); if jx<1||jx>nx||jy<1||jy>ny||closed(jx,jy), continue; end
        pos=[xv(jx),yv(jy)]; th=atan2(yv(jy)-yv(iy),xv(jx)-xv(ix));
        clr=ComputeVehicleClearance([pos th],scenario.obstacles,cfg); if clr<opt.margin, continue; end
        step=opt.res*norm(mov(k,:)); edge=step*(1+opt.clearanceWeight/(clr+0.05));
        ng=G(ix,iy)+edge;
        if ng<G(jx,jy)
            G(jx,jy)=ng; parent(jx,jy,1)=int32(ix); parent(jx,jy,2)=int32(iy);
            h=heur([jx jy],goal,opt.res);
            if opt.adaptive
                % Adaptive weighted-A* inspired by alpha=max(C/(H'-H),1).
                denom=max(abs(h-heur([ix iy],goal,opt.res)),1e-3); alpha=max(edge/denom,1); alpha=min(alpha,2.5);
            else, alpha=1; end
            F(jx,jy)=ng+alpha*h; open(jx,jy)=true;
        end
    end
end
if ~closed(goal(1),goal(2)), path=[]; return; end
idx=goal; xy=zeros(0,2);
while ~(idx(1)==start(1)&&idx(2)==start(2))
    xy=[xv(idx(1)) yv(idx(2));xy]; %#ok<AGROW>
    p=squeeze(parent(idx(1),idx(2),:))'; if all(p==0), path=[]; return; end; idx=double(p);
end
xy=[qStart(1:2);xy;qGoal(1:2)]; path=CM_PathHeading(xy,1); path(1,3)=qStart(3); path(end,3)=qGoal(3);
end
function k=nearest(v,x), [~,k]=min(abs(v-x)); end
function h=heur(a,b,res), h=res*norm(double(a)-double(b)); end
function s=def(s,varargin)
for k=1:2:numel(varargin)
    n=varargin{k}; v=varargin{k+1};
    if ~isfield(s,n),s.(n)=v;end
end
end
