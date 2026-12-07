function result=FP_render(root)
% Saved data only: editable MATLAB graphics; no planner/control calls.
input=load(fullfile(root,'data','input_data.mat'),'D');D=input.D;
if isstruct(D.cases),D.cases=num2cell(D.cases);end
name=char(D.name);mode=char(D.mode);C=D.colors;names=cellstr(D.names);markers=cellstr(D.markers);
fs=9;nr=1;nc=1;wcm=18;hcm=9;
switch mode
 case 'overview',nr=2;nc=3;hcm=15;
 case 'bars',nr=1;nc=3;hcm=9;
 case 'summary',nc=numel(D.selectedMetrics);hcm=9;if nc==1,wcm=12;hcm=9;end
 case 'outcomes',wcm=18;hcm=9;
 case 'allpaths',nr=5;nc=7;wcm=42;hcm=23;
 case {'paths','tracking'},nr=2;nc=4;wcm=26;hcm=11;
 case 'errors',nr=3;nc=1;wcm=18;hcm=17;
 otherwise,nr=2;nc=4;wcm=26;hcm=15;
end
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1 1 wcm hcm], ...
 'PaperUnits','centimeters','PaperPosition',[0 0 wcm hcm],'Name',name,'NumberTitle','off');
cleanup=onCleanup(@()closeIfOpen(f));
tl=tiledlayout(f,nr,nc,'TileSpacing','compact','Padding','compact');
if any(strcmp(mode,{'velocity','steering'})),tl.TileSpacing='loose';end
metricNames=cellstr(D.metricKeys);labels=cellstr(D.labels);units=cellstr(D.units);
switch mode
 case {'overview','summary','bars'}
  for z=1:numel(D.selectedMetrics)
   k=D.selectedMetrics(z);ax=nexttile(tl);hold(ax,'on');
   if strcmp(mode,'bars')
    j=find(abs(D.widths-D.width)<1e-9,1);y=D.means(:,j,k);e=D.sd(:,j,k);n=D.counts(:,j,k);
    for i=1:7,bar(ax,i,y(i),.68,'FaceColor',C(i,:),'EdgeColor','none');end
    good=isfinite(e)&n>=2;errorbar(ax,find(good),y(good),e(good),'k.','LineWidth',.9,'CapSize',5);
    top=max(y+max(e,0),[],'omitnan');if isempty(top)||top<=0,top=1;end
    ylim(ax,[0 top*1.28]);xticks(ax,1:7);xticklabels(ax,names);xtickangle(ax,48);
    for i=1:7
     if isfinite(y(i)),text(ax,i,y(i)+max(0,e(i))+.035*top,sprintf('n=%d',n(i)),'HorizontalAlignment','center','FontSize',8);
     else,text(ax,i,.05*top,'n=0','HorizontalAlignment','center','FontSize',8);end
    end
   else
    handles=gobjects(7,1);
    for i=1:7
     lw=1.35;if i==7,lw=1.9;end
     y=squeeze(D.means(i,:,k));e=squeeze(D.sd(i,:,k));n=squeeze(D.counts(i,:,k));
     handles(i)=plot(ax,D.widths,y,'Color',C(i,:),'Marker',markers{i},'MarkerSize',5,'LineWidth',lw,'DisplayName',names{i});
     good=isfinite(e)&n>=2;if any(good),errorbar(ax,D.widths(good),y(good),e(good),'LineStyle','none','Color',C(i,:),'LineWidth',.85,'CapSize',4,'HandleVisibility','off');end
    end
    xticks(ax,D.widths);xticklabels(ax,compose('%.1f',D.widths));xlim(ax,[4.4 6.6]);xlabel(ax,'Parking aisle width (m)');
    if z==numel(D.selectedMetrics),lg=legend(ax,handles,names,'NumColumns',min(4,7),'Orientation','horizontal','FontSize',8,'Interpreter','none');lg.Layout.Tile='south';end
   end
   ylabel(ax,sprintf('%s (%s)',shortlabel(metricNames{k}),units{k}),'Interpreter','tex');
   if strcmp(metricNames{k},'Tracking_maxLateralError')
    upper=D.means(:,:,k)+D.sd(:,:,k);upper=max(upper,[],'all','omitnan');ylim(ax,[0 max(1,upper*1.12)]);
   end
   title(ax,sprintf('(%c) %s',96+z,shortlabel(metricNames{k})),'Interpreter','none','FontWeight','normal');
   if contains(metricNames{k},'Clearance')||contains(metricNames{k},'clearance'),thresholdLine(ax,.15);end
   if strcmp(metricNames{k},'PlanningComputeTime_s'),yline(ax,D.nativeBudget,':','Color',[.35 .35 .35],'HandleVisibility','off');text(ax,.98,.94,'120 s budget','Units','normalized','VerticalAlignment','top','HorizontalAlignment','right','FontSize',7);end
   if strcmp(metricNames{k},'Path_maxCurvature'),thresholdLine(ax,D.maxCurvature);end
   if strcmp(metricNames{k},'Path_maxCurvatureRate'),thresholdLine(ax,D.maxCurvatureRate);end
  end
 case 'outcomes'
  ax=nexttile(tl);hold(ax,'on');low=[.95 .96 .98];high=[.25 .55 .75];
  for i=1:7,for j=1:5
   x=D.widths(j);ratio=double(D.passes(i,j))/double(D.totals(i,j));color=low+(high-low)*ratio;
   patch(ax,x+[-.25 .25 .25 -.25],i+[-.5 -.5 .5 .5],color,'EdgeColor','w','LineWidth',1);
   text(ax,x,i,sprintf('%d/%d',D.passes(i,j),D.totals(i,j)),'HorizontalAlignment','center','FontSize',11,'Color','k');
  end,end
  ax.YDir='reverse';xlim(ax,[4.25 6.75]);ylim(ax,[.5 7.5]);
  xticks(ax,D.widths);xticklabels(ax,compose('%.1f',D.widths));yticks(ax,1:7);yticklabels(ax,names);xlabel(ax,'Parking aisle width (m)');
  hh=gobjects(4,1);for k=1:4,hh(k)=patch(ax,nan,nan,low+(high-low)*(k-1)/3,'EdgeColor','none');end
  lg=legend(ax,hh,{'0/3','1/3','2/3','3/3'},'NumColumns',4,'Orientation','horizontal','Interpreter','none');lg.Layout.Tile='south';
  title(ax,'Complete-process passes / three nominal repetitions','FontWeight','normal','FontSize',10);
 case {'paths','allpaths','tracking'}
  for z=1:numel(D.cases)
   c=D.cases{z};ax=nexttile(tl);hold(ax,'on');i=find(strcmp(cellstr(D.ids),c.id));
   drawMap(ax,c);
   if strcmp(mode,'tracking')
    if ~isempty(c.reference),plot(ax,c.reference(:,2),c.reference(:,3),'-','Color',C(i,:),'LineWidth',1.5);end
    if ~isempty(c.actual),plot(ax,c.actual(:,2),c.actual(:,3),'k--','LineWidth',1.1);end
   else
    if ~isempty(c.physical)&&c.spatial
     plot(ax,c.physical(:,1),c.physical(:,2),'-','Color',C(i,:),'LineWidth',1.5);
     for p=unique(round(linspace(1,size(c.physical,1),4))),body(ax,c.physical(p,1:3),c.vehicle,C(i,:),.07,'-');end
    else
     candidate=c.final;if isempty(candidate),candidate=c.raw;end
     if ~isempty(candidate),plot(ax,candidate(:,1),candidate(:,2),'--','Color',[.55 .55 .55],'LineWidth',1.1);end
    end
    if ~isempty(c.actual),plot(ax,c.actual(:,2),c.actual(:,3),'k:','LineWidth',1.2);end
   end
   body(ax,c.start,c.vehicle,[.2 .4 .2],0,'--');body(ax,c.goal,c.vehicle,[.35 .35 .35],0,'--');
   plot(ax,c.start(1),c.start(2),'o','Color',[.2 .4 .2],'MarkerSize',4);plot(ax,c.goal(1),c.goal(2),'kx','MarkerSize',5);
   axis(ax,'equal');xlim(ax,[-12.6 12.6]);ylim(ax,[-7.1 7.6]);xticks(ax,[-10 0 10]);yticks(ax,[-5 0 5]);xlabel(ax,'x (m)');ylabel(ax,'y (m)');
   if strcmp(mode,'allpaths'),title(ax,sprintf('%s | %.1f m',c.name,c.width),'FontSize',9,'Interpreter','none','FontWeight','normal');
   else,title(ax,sprintf('(%c) %s',96+z,c.name),'Interpreter','none','FontWeight','normal');end
   if ~c.full && (~isempty(c.physical)||~isempty(c.reference))
    reason='No certified path';if c.spatial,reason='Complete process failed';end
    text(ax,0,6.7,reason,'Color',[.5 .1 .1],'HorizontalAlignment','center','FontSize',8,'Interpreter','none');
   end
   if isempty(c.physical)&&isempty(c.reference),text(ax,0,6.5,'Seed 2: no candidate saved','HorizontalAlignment','center','FontSize',8,'Color',[.5 .1 .1],'BackgroundColor','w');end
  end
  if ~strcmp(mode,'allpaths')
   ax=nexttile(tl,8);axis(ax,'off');hold(ax,'on');
   if strcmp(mode,'tracking'),h1=plot(ax,nan,nan,'-','Color',C(1,:),'LineWidth',1.5);str='Reference';
   else,h1=plot(ax,nan,nan,'-','Color',C(1,:),'LineWidth',1.5);str='Accepted physical path';end
   h2=plot(ax,nan,nan,'k:','LineWidth',1.2);h3=plot(ax,nan,nan,'--','Color',[.55 .55 .55]);h4=plot(ax,nan,nan,'o','Color',[.2 .4 .2]);h5=plot(ax,nan,nan,'kx');
   if strcmp(mode,'tracking'),h2.LineStyle='--';end
   legend(ax,[h1 h2 h3 h4 h5],{str,'Actual tracking','Unaccepted candidate','Initial rear axle','Goal rear axle'},'Location','north','FontSize',8,'Interpreter','none','Box','off');
   text(ax,.5,.10,{'Seed 2 for every model','Same geometry scale','Rear-axle vehicle geometry'},'Units','normalized','HorizontalAlignment','center','FontSize',8);
  else
   ax=findobj(f,'Type','axes');ax=ax(1);hold(ax,'on');h1=plot(ax,nan,nan,'b-');h2=plot(ax,nan,nan,'k:');h3=plot(ax,nan,nan,'--','Color',[.55 .55 .55]);lg=legend(ax,[h1 h2 h3],{'Accepted physical path','Actual tracking','Unaccepted candidate'},'NumColumns',3,'Interpreter','none');lg.Layout.Tile='south';
  end
 case 'errors'
  titles={'Lateral tracking error','Heading tracking error','Position tracking error'};yl={'Lateral error (mm)','Heading error (deg)','Position error (mm)'};cols=[8 9 10];mult=[1000 180/pi 1000];
  maxt=maxTime(D.cases,'actual');
  for z=1:3
   ax=nexttile(tl);hold(ax,'on');hh=gobjects(7,1);
   for i=1:7,c=D.cases{i};a=c.actual;lw=1.35;if i==7,lw=1.9;end
    if isempty(a),hh(i)=plot(ax,nan,nan,'Color',C(i,:),'Marker',markers{i});else,hh(i)=plot(ax,a(:,1),a(:,cols(z))*mult(z),'Color',C(i,:),'LineWidth',lw,'Marker',markers{i},'MarkerSize',4,'MarkerIndices',unique(round(linspace(1,size(a,1),12))));end
   end
   xlim(ax,[0 maxt]);xlabel(ax,'Time (s)');ylabel(ax,yl{z});title(ax,sprintf('(%c) %s',96+z,titles{z}),'FontWeight','normal');
   if z==3,lg=legend(ax,hh,names,'NumColumns',4,'Orientation','horizontal','FontSize',8,'Interpreter','none');lg.Layout.Tile='south';end
  end
  if abs(D.width-4.5)<1e-8,txt='Seed 2; I-RRT has no tracking record at 4.5 m';else,txt='Seed 2; saved time-synchronized tracking errors';end
  title(tl,txt,'FontName','Times New Roman','FontSize',10,'FontWeight','normal');
 otherwise
  maxt=maxTime(D.cases,'reference');if strcmp(mode,'clearance'),maxt=max(maxt,maxTime(D.cases,'actual'));end
  if strcmp(mode,'velocity'),leftRange=dataRange(D.cases,'reference',5,1);rightRange=dataRange(D.cases,'reference',7,1);
  elseif strcmp(mode,'steering'),leftRange=dataRange(D.cases,'reference',6,1);rightRange=leftRange;rightRange=atan(D.cases{1}.vehicle.wheelbase*rightRange)*180/pi;
  else,leftRange=[0 maxClearance(D.cases)*1.08];rightRange=[];end
  for i=1:7
   c=D.cases{i};ax=nexttile(tl);hold(ax,'on');title(ax,sprintf('(%c) %s',96+i,c.name),'Interpreter','none','FontWeight','normal');xlabel(ax,'Time (s)');xlim(ax,[0 maxt]);
   if isempty(c.reference)
    if strcmp(mode,'velocity')
     yyaxis(ax,'left');ylim(ax,leftRange);ylabel(ax,'Reference speed (m/s)');yyaxis(ax,'right');ylim(ax,rightRange);ylabel(ax,'Acceleration (m/s^2)');ax.YAxis(1).Color=[.15 .15 .15];ax.YAxis(2).Color=[.35 .35 .35];
    elseif strcmp(mode,'steering')
     yyaxis(ax,'left');ylim(ax,leftRange);ylabel(ax,'Reference curvature (m^{-1})');yyaxis(ax,'right');ylim(ax,rightRange);ylabel(ax,'Reference steering (deg)');ax.YAxis(1).Color=[.15 .15 .15];ax.YAxis(2).Color=[.35 .35 .35];
    else,ylim(ax,leftRange);ylabel(ax,'Sampled body clearance (m)');thresholdLine(ax,D.threshold);end
    text(ax,.5,.5,{'No valid reference','Seed 2 failed'},'Units','normalized','HorizontalAlignment','center','FontSize',9,'BackgroundColor','w');continue
   end
   if strcmp(mode,'velocity')
    yyaxis(ax,'left');plot(ax,c.reference(:,1),c.reference(:,5),'-','Color',C(i,:),'LineWidth',1.4);ylabel(ax,'Reference speed (m/s)');ylim(ax,leftRange);ax.YAxis(1).Color=[.15 .15 .15];
    yyaxis(ax,'right');plot(ax,c.reference(:,1),c.reference(:,7),'--','Color',[.35 .35 .35],'LineWidth',1.2);ylabel(ax,'Acceleration (m/s^2)');ylim(ax,rightRange);ax.YAxis(2).Color=[.35 .35 .35];
   elseif strcmp(mode,'steering')
    yyaxis(ax,'left');plot(ax,c.reference(:,1),c.reference(:,6),'-','Color',C(i,:),'LineWidth',1.4);ylabel(ax,'Reference curvature (m^{-1})');ylim(ax,leftRange);ax.YAxis(1).Color=[.15 .15 .15];
    yyaxis(ax,'right');plot(ax,c.reference(:,1),c.referenceSteering*180/pi,'--','Color',[.35 .35 .35],'LineWidth',1.2);ylabel(ax,'Reference steering (deg)');ylim(ax,rightRange);ax.YAxis(2).Color=[.35 .35 .35];
   else
    plot(ax,c.reference(:,1),c.referenceClearance,'-','Color',C(i,:),'LineWidth',1.4);
    if ~isempty(c.actual),plot(ax,c.actual(:,1),c.actualClearance,'k--','LineWidth',1.1);end
    ylabel(ax,'Sampled body clearance (m)');ylim(ax,leftRange);thresholdLine(ax,D.threshold);
   end
  end
  ax=nexttile(tl,8);axis(ax,'off');hold(ax,'on');h1=plot(ax,nan,nan,'b-','LineWidth',1.4);h2=plot(ax,nan,nan,'--','Color',[.35 .35 .35],'LineWidth',1.2);
  if strcmp(mode,'velocity'),str={'Reference speed','Reference acceleration'};
  elseif strcmp(mode,'steering'),str={'Reference curvature','Reference steering'};
  else,str={'Reference sampled clearance','Actual sampled clearance'};end
  hh=[h1 h2];
  if strcmp(mode,'clearance'),hh(3)=plot(ax,nan,nan,'--','Color',[.35 .35 .35],'LineWidth',.85);str{3}='0.15 m safety threshold';end
  legend(ax,hh,str,'Location','north','Interpreter','none','FontSize',8,'Box','off');
  text(ax,.5,.2,{'Seed 2 for every model','Original time in seconds','No trajectory time normalization'},'Units','normalized','HorizontalAlignment','center','FontSize',8);
end
if strcmp(name,'Fig13_Safety_Clearance'),title(tl,'Dashed line: 0.15 m safety threshold','FontName','Times New Roman','FontSize',10,'FontWeight','normal');end
if strcmp(name,'Fig14_Curvature_Constraints'),title(tl,sprintf('Physical limits: curvature %.4g m^{-1}; spatial rate %.3g m^{-2}',D.maxCurvature,D.maxCurvatureRate),'FontName','Times New Roman','FontSize',10,'FontWeight','normal','Interpreter','tex');end
% Actual font/objects remain editable. No raster images are placed in figures.
set(findall(f,'-property','FontName'),'FontName','Times New Roman');
axesList=findall(f,'Type','axes');for ax=reshape(axesList,1,[]),ax.FontSize=fs;ax.LineWidth=.8;ax.Box='off';ax.TickLabelInterpreter='none';ax.XGrid='on';ax.YGrid='on';ax.GridAlpha=.12;end
set(findall(f,'Type','legend'),'FontName','Times New Roman');
drawnow;
savefig(f,fullfile(root,[name '.fig']));
exportgraphics(f,fullfile(root,[name '.pdf']),'ContentType','vector','BackgroundColor','white');
exportgraphics(f,fullfile(root,[name '.png']),'Resolution',600,'BackgroundColor','white');
save(fullfile(root,[name '_data.mat']),'D','-v7');
% CSV is copied from standalone immutable source so every invocation re-exports it.
csvInput=fullfile(root,'data','plot_data.csv');csvOutput=fullfile(root,[name '_data.csv']);
if isfile(csvInput),copyfile(csvInput,csvOutput);elseif isfile(csvOutput),copyfile(csvOutput,csvInput);else,error('Missing plotting CSV');end
close(f);
opened=openfig(fullfile(root,[name '.fig']),'invisible');
qa=struct('name',name,'mode',mode,'success',true,'axes',numel(findall(opened,'Type','axes')),'lines',numel(findall(opened,'Type','line')),'patches',numel(findall(opened,'Type','patch')),'errorbars',numel(findall(opened,'Type','errorbar')),'bars',numel(findall(opened,'Type','bar')),'legends',numel(findall(opened,'Type','legend')),'images',numel(findall(opened,'Type','image')),'matlab',version,'allFontsTimes',true);
qa.renderSource=mfilename('fullpath');qa.dataRoot=root;
fonts=findall(opened,'-property','FontName');for i=1:numel(fonts),qa.allFontsTimes=qa.allFontsTimes&&strcmp(fonts(i).FontName,'Times New Roman');end
close(opened);fid=fopen(fullfile(root,'figure_QA.json'),'w');fprintf(fid,'%s',jsonencode(qa));fclose(fid);result=qa;
fprintf('FIGURE_DONE %s axes=%d lines=%d errorbars=%d\n',name,qa.axes,qa.lines,qa.errorbars);
end
function txt=shortlabel(key)
switch key
 case 'PlanningComputeTime_s',txt='Planning time';case 'Path_pathLength',txt='Path length';case 'Tracking_rmsLateralError',txt='RMS lateral error';case 'Tracking_maxLateralError',txt='Max. lateral error';case 'Tracking_terminalPositionError',txt='Terminal position error';case 'Path_sampledMinClearance',txt='Path sampled clearance';case 'Path_clearanceLowerBound',txt='Path certified lower bound';case 'Tracking_clearanceLowerBound',txt='Actual certified lower bound';case 'Path_maxCurvature',txt='Maximum curvature';case 'Path_maxCurvatureRate',txt='Spatial curvature rate';case 'Path_gearSwitches',txt='Gear switches';case 'Path_stationarySteeringEvents',txt='Stationary steering';case 'Time_duration',txt='Reference duration';otherwise,txt=key;
end
end
function thresholdLine(ax,value)
yline(ax,value,'--','Color',[.35 .35 .35],'LineWidth',.85,'HandleVisibility','off');
end
function drawMap(ax,c)
for k=1:size(c.obstacles,1),o=c.obstacles(k,:);plot(ax,o([1 3]),o([2 4]),'k-','LineWidth',1.3);end
end
function body(ax,q,v,color,alpha,style)
p=[v.front v.width/2;v.front -v.width/2;-v.rear -v.width/2;-v.rear v.width/2];R=[cos(q(3)) -sin(q(3));sin(q(3)) cos(q(3))];p=p*R'+reshape(q(1:2),1,2);
patch(ax,p(:,1),p(:,2),color,'FaceColor',color,'FaceAlpha',alpha,'EdgeColor',color,'LineWidth',.6,'LineStyle',style);
end
function maxt=maxTime(cases,field)
maxt=0;for k=1:numel(cases),a=cases{k}.(field);if ~isempty(a),maxt=max(maxt,max(a(:,1)));end,end
maxt=max(1,maxt)*1.01;
end
function range=dataRange(cases,field,col,scale)
lo=0;hi=0;for k=1:numel(cases),a=cases{k}.(field);if ~isempty(a),lo=min(lo,min(a(:,col))*scale);hi=max(hi,max(a(:,col))*scale);end,end
pad=max(.01,(hi-lo)*.08);range=[lo-pad hi+pad];
end
function x=maxClearance(cases)
x=1;for i=1:numel(cases),c=cases{i};x=max([x;c.referenceClearance(:);c.actualClearance(:)]);end
end
function closeIfOpen(f)
if isgraphics(f),close(f);end
end
