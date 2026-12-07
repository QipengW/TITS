function [path,work]=RP_RSConnect(start,goal,sc,cfg,limit)
% Independent nonholonomic connector. No DMU terminal/PSO/EFS calls.
if nargin<5,limit=8;end
path=[];work=0;
rs=reedsSheppConnection('MinTurningRadius',cfg.vehicle.Rmin+1e-4);
[segments,costs]=connect(rs,start,goal,'PathSegments','all');[~,order]=sort(costs);
for index=order(:)'
    if work>=limit,break;end
    ss=segments{index};if ~isfinite(ss.Length)||ss.Length<1e-10,continue;end
    work=work+1;s=unique([0:.04:ss.Length,ss.Length,cumsum(abs(ss.MotionLengths))]);
    s=s(s>=0&s<=ss.Length+1e-9);[q,dirs]=interpolate(ss,s);
    if numel(dirs)~=size(q,1),continue;end
    dirs=sign(dirs(:));dirs(dirs==0)=1;
    % Outgoing gear must follow each segment, including an exact cusp row.
    dxy=diff(q(:,1:2));g=sign(sum(dxy.*[cos(q(1:end-1,3)),sin(q(1:end-1,3))],2));
    g(g==0)=1;candidate=[q,[g;g(end)]];
    if all(CM_ClearanceProfile(candidate,sc,cfg)>=cfg.safe.minClearance)
        path=candidate;return;
    end
end
end
