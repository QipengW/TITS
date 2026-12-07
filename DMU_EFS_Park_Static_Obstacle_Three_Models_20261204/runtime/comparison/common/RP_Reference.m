function out=RP_Reference(sc,cfg,seconds)
% Bidirectional reference generation, independently implemented from B00.
% Reverse search is explicitly allowed by the B04 source paper.
if nargin<3,seconds=40;end
clock=tic;
reverse=sc;reverse.qStart=sc.qGoal;reverse.qGoal=sc.qStart;
back=RP_Lattice(reverse,cfg,struct('seconds',seconds*.65,'nodes',64000));
if back.success
    p=flipud(back.path);d=diff(p(:,1:2));g=sign(sum(d.*[cos(p(1:end-1,3)),sin(p(1:end-1,3))],2));g(g==0)=1;
    p(:,4)=[g;g(end)];out=back;out.path=p;out.direction='reverse';out.reverseSearch=back;
else
    out=RP_Lattice(sc,cfg,struct('seconds',max(0,seconds-toc(clock)),'nodes',64000));
    out.direction='forward';out.reverseSearch=back;
end
out.totalTime=toc(clock);
end
