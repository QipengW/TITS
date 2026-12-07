function out=join(a,b)
%JOIN Merge a common endpoint, retaining the outgoing gear of the next segment.
if isempty(a),out=b;return;end
if isempty(b),out=a;return;end
if norm(a(end,1:2)-b(1,1:2))<1e-5
    if abs(a(end,5)-b(1,5))>1e-8
        % A zero-speed steering event: keep both endpoint curvatures.
        out=[a;b];
    else
        a(end,4:5)=b(1,4:5);out=[a;b(2:end,:)];
    end
else
    error('dmu:join','Attempt to concatenate disconnected paths.');
end
end
