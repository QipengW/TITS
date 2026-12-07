function out=reversePath(path)
%REVERSEPATH Reverse traversal, not vehicle body orientation.
out=flipud(path);
out(1:end-1,4)=-flipud(path(1:end-1,4));
out(end,4)=out(end-1,4);
end
