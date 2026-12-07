function boxes=CM_ClosedRectangles(obstacles)
% Filled rectangles encoded as four consecutive axis-aligned closed edges.
% Preserve historical open segments. Cache geometry only, never planner state.
persistent previous cached
if isequal(obstacles,previous),boxes=cached;return;end
boxes=zeros(0,4);
for k=1:size(obstacles,1)-3
 e=obstacles(k:k+3,:);a=e(:,1:2);b=e(:,3:4);
 if max(abs(b-circshift(a,-1)),[],'all')>1e-10,continue;end
 if any((abs(a(:,1)-b(:,1))>1e-10)&(abs(a(:,2)-b(:,2))>1e-10)),continue;end
 x=unique(a(:,1));y=unique(a(:,2));
 if numel(x)==2&&numel(y)==2&&size(unique(a,'rows'),1)==4
  boxes(end+1,:)=[x(1),y(1),x(2),y(2)]; %#ok<AGROW>
 end
end
previous=obstacles;cached=boxes;
end
