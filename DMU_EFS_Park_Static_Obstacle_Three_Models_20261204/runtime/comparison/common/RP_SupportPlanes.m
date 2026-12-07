function planes=RP_SupportPlanes(poses,sc,cfg,radius)
% Reference-selected separating signs; smooth candidate footprint constraints.
% Conservative support-halfspace adaptation, not paper triangle-area formula.
local=[cfg.vehicle.L+cfg.vehicle.LF,cfg.vehicle.width/2;cfg.vehicle.L+cfg.vehicle.LF,-cfg.vehicle.width/2; ...
    -cfg.vehicle.LB,-cfg.vehicle.width/2;-cfg.vehicle.LB,cfg.vehicle.width/2];
planes=cell(size(poses,1),1);bodyRadius=max(hypot(local(:,1),local(:,2)));
for i=1:size(poses,1)
    pose=poses(i,:);R=[cos(pose(3)),-sin(pose(3));sin(pose(3)),cos(pose(3))];vertices=local*R'+pose(1:2);active=[];
    for j=1:size(sc.obstacles,1)
        line=reshape(sc.obstacles(j,:),2,2)';a=line(1,:);b=line(2,:);ab=b-a;
        ratio=max(0,min(1,dot(pose(1:2)-a,ab)/max(dot(ab,ab),eps)));near=a+ratio*ab;
        if norm(pose(1:2)-near)>bodyRadius+sqrt(2)*radius+cfg.safe.minClearance,continue;end
        normals=[[-ab(2),ab(1)];R'];
        for v=1:4,normals=[normals;vertices(v,:)-a;vertices(v,:)-b];end %#ok<AGROW>
        norms=hypot(normals(:,1),normals(:,2));normals=normals(norms>1e-12,:)./norms(norms>1e-12);
        normals=[normals;-normals];best=-inf;selected=[1 0];offset=0;
        for n=1:size(normals,1)
            normal=normals(n,:);boundary=max(line*normal');gap=min(vertices*normal')-boundary;
            if gap>best,best=gap;selected=normal;offset=boundary;end
        end
        active=[active;selected,offset]; %#ok<AGROW>
    end
    planes{i}=active;
end
end
