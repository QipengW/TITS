function initial=B04_CubicInitialTrajectory(reference,cfg,baseIntervals,fractions)
% Paper Eq.(6)-(7): per-gear cubic s(t), zero speed at both ends.
% Time is enlarged as needed for common speed/acceleration/jerk bounds.
if nargin<3,baseIntervals=40;end
if nargin<4,fractions=(1:7)/8;end
s=[0;cumsum(hypot(diff(reference(:,1)),diff(reference(:,2))))];[s,keep]=unique(s,'last');ref=reference(keep,:);ref(:,3)=unwrap(ref(:,3));
gear=sign(ref(:,4));gear(gear==0)=1;cuts=unique([1;find(diff(gear)~=0)+1;numel(s)]);
S=diff(s(cuts));duration=1.02*max([1.5*S,sqrt(6*S/.6),(12*S).^(1/3)],[],2);
bounds=[0;cumsum(duration)];time=sort([linspace(0,bounds(end),baseIntervals+1)';bounds]);time=time([true;diff(time)>1e-9]);
[arc,v,a,g]=profile(time);pose=interp1(s,ref(:,1:3),arc);dt=diff(time);referenceAll=pose;
for tau=fractions
    [partial,~,~,~]=profile(time(1:end-1)+tau*dt);referenceAll=[referenceAll;interp1(s,ref(:,1:3),partial)]; %#ok<AGROW>
end
initial=struct('pose',pose,'velocity',v,'acceleration',a,'gear',g,'arc',arc,'time',time, ...
    'duration',bounds(end),'timeFractions',dt/bounds(end),'referenceAll',referenceAll, ...
    'gearIntervalDurations',duration,'gearArcLengths',S,'definition','Per-gear cubic position, zero endpoint velocities; dynamic feasibility subsequently optimized');
    function [arc,v,a,g]=profile(t)
        arc=zeros(size(t));v=arc;a=arc;g=arc;
        for index=1:numel(t)
            segment=find(bounds<=t(index)+1e-10,1,'last');segment=min(segment,numel(duration));
            u=max(0,min(1,(t(index)-bounds(segment))/duration(segment)));signGear=gear(cuts(segment));
            arc(index)=s(cuts(segment))+S(segment)*(3*u^2-2*u^3);
            v(index)=signGear*6*S(segment)/duration(segment)*u*(1-u);
            a(index)=signGear*6*S(segment)/duration(segment)^2*(1-2*u);g(index)=signGear;
        end
    end
end
