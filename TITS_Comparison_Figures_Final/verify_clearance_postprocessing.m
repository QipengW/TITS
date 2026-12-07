function report=verify_clearance_postprocessing()
% Recompute only saved-pose geometry using the batch's preserved collision code.
root=fileparts(mfilename('fullpath'));folder=fullfile(root,'Fig09_All_Widths_Parking_Paths');
previousPath=path;cleanup=onCleanup(@()path(previousPath));addpath(fullfile(folder,'helpers'));
s=load(fullfile(folder,'data','input_data.mat'),'D');cases=s.D.cases;
report=struct('ID',{},'Width_m',{},'Series',{},'N',{},'MaxAbsDifference',{},'passed',{});
for i=1:numel(cases)
 c=cases{i};sc=struct('obstacles',c.obstacles);cfg=struct('vehicle',c.vehicle);
 for series={'reference','actual'}
  key=series{1};a=c.(key);if isempty(a),continue;end
  recalculated=zeros(size(a,1),1);
  for k=1:size(a,1),recalculated(k)=FP_clearance(a(k,2:4),sc,cfg);end
  saved=c.([key 'Clearance']);difference=max(abs(recalculated-saved(:)));
  report(end+1)=struct('ID',c.id,'Width_m',c.width,'Series',key,'N',size(a,1),'MaxAbsDifference',difference,'passed',difference<=1e-10); %#ok<AGROW>
 end
 fprintf('GEOMETRY_RECONCILED %s width=%.1f\n',c.id,c.width);
end
writetable(struct2table(report),fullfile(root,'audit','clearance_matlab_reconciliation.csv'));
fid=fopen(fullfile(root,'audit','clearance_matlab_reconciliation.json'),'w');fprintf(fid,'%s',jsonencode(report));fclose(fid);
assert(all([report.passed]),'Saved-trajectory clearance postprocessing does not match batch geometry');
end
