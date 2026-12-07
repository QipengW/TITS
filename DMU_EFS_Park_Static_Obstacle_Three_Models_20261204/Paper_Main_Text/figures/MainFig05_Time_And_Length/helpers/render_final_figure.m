function qa=render_final_figure(root)
% Standalone renderer: all source arrays and tables are inside this folder.
f=dir(fullfile(root,'*_data.mat'));assert(numel(f)==1);D=load(fullfile(root,f.name));
T=readtable(fullfile(root,[char(D.FigureName) '_data.csv']),'TextType','string');
U=readtable(fullfile(root,'data','Responses.csv'),'TextType','string');
C=cells(D.Cases);M=cells(D.Maps);ids=string(D.Models(:));labels=string(D.Labels(:));
colors=[0,.447,.741;.466,.674,.188;.635,.078,.184];
set(groot,'defaultAxesFontName','Times New Roman','defaultTextFontName','Times New Roman','defaultAxesFontSize',8,'defaultTextFontSize',8,'defaultAxesLineWidth',.7,'defaultLineLineWidth',1.1);
n=D.FigureNumber;widths=[4.5,5.5,6.5];qa={};
if ismember(n,[1,3,4,5,12]),versions=widths;else,versions=5.5;end
for w=versions
 fig=figure('Visible','off','Color','w','Units','inches','Position',[.5 .5 7.16 5.1]);
 if ismember(n,[2,7,8,9,11,13,20]),fig.Position(4)=9.1;end
 if n==1,fig.Position(4)=4.0;end
 if ismember(n,[3,4]),fig.Position(4)=4.3;end
 if n==19,fig.Position(4)=4.3;end
 if n==5,fig.Position(3:4)=[7.16,9.1];end
 stem=char(D.FigureName);if w~=5.5,stem=[stem sprintf('_W%d',round(w*10))];end
 switch n
  case 1
   tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
   for map=["S0","S1","S2","N1","N2"]
    ax=nexttile;md=findmap(M,map,w);drawmap(ax,md);body(ax,md.qStart,[.1,.5,.1]);plot(ax,md.qStart(1),md.qStart(2),'go','MarkerFaceColor','g');plot(ax,md.qGoal(1),md.qGoal(2),'kp','MarkerFaceColor','k');
    title(ax,sprintf('%s, W=%.1f m',map,w));text(ax,-11,-5.2,'Slot: 2.5 x 6.0 m','FontSize',7);
   end
   ax=nexttile;axis(ax,'off');text(ax,0,1,{'Solid gray: original boundary','Orange: new solid rectangle','Brown: historical added segment','Green circle: start','Black pentagram: goal','Vehicle: 4.455 x 1.916 m'},'VerticalAlignment','top');
  case 2
   tiledlayout(5,3,'TileSpacing','compact','Padding','compact');
   for map=["S0","S1","S2","N1","N2"],for ww=widths
    ax=nexttile;md=findmap(M,map,ww);c=findcase(C,map,"B00",ww);drawcase(ax,md,c,colors(end,:),true);title(ax,casetitle(c,map,"B00",ww),'Interpreter','none');
   end,end
  case {3,4}
   if n==3,map="N1";else,map="N2";end
   tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
   for j=1:numel(ids),ax=nexttile;md=findmap(M,map,w);c=findcase(C,map,ids(j),w);drawcase(ax,md,c,colors(j,:),true);title(ax,casetitle(c,map,labels(j),w),'Interpreter','none');end
   ax=nexttile;axis(ax,'off');text(ax,0,1,{'Solid: accepted/public candidate','Dashed magenta: actual tracking','Dotted gray: native raw candidate','Light outlines: full vehicle body','x: gear change','Red: planned minimum witness','Magenta: tracked minimum witness','Repeat 1 fixed; failures retained'},'VerticalAlignment','top','FontSize',7);
  case 5
   tiledlayout(5,numel(ids),'TileSpacing','compact','Padding','compact');
   for map=["S0","S1","S2","N1","N2"],for j=1:numel(ids)
    ax=nexttile;md=findmap(M,map,w);c=findcase(C,map,ids(j),w);drawcase(ax,md,c,colors(j,:),false);title(ax,casetitle(c,map,ids(j),w),'FontSize',7,'Interpreter','none');
   end,end
  case 19
   tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
   for map=["S0","S1","S2","N1","N2"]
    ax=nexttile;md=findmap(M,map,w);drawmap(ax,md);missing=strings(0);failed=strings(0);
    for j=1:numel(ids)
     c=findcase(C,map,ids(j),w);
     if isempty(c)||isempty(c.Accepted),missing(end+1)=ids(j);continue;end
     style='-';if ~truth(c.Metrics.FullPassed),style='--';failed(end+1)=ids(j);end
     plot(ax,c.Accepted(:,1),c.Accepted(:,2),style,'Color',colors(j,:),'LineWidth',1.0+.4*(j==numel(ids)),'HandleVisibility','off');
    end
    plot(ax,md.qStart(1),md.qStart(2),'go','MarkerFaceColor','g','MarkerSize',3,'HandleVisibility','off');plot(ax,md.qGoal(1),md.qGoal(2),'kp','MarkerFaceColor','k','MarkerSize',5,'HandleVisibility','off');
    title(ax,sprintf('%s, W=%.1f m',map,w));
    note="";if ~isempty(missing),note="No path: "+strjoin(missing,', ');end
    if ~isempty(failed),note=note+newline+"Incomplete: "+strjoin(failed,', ');end
    if strlength(strtrim(note)),text(ax,.01,.02,strtrim(note),'Units','normalized','FontSize',6,'Interpreter','none','VerticalAlignment','bottom','BackgroundColor','w');end
   end
   ax=nexttile;hold(ax,'on');h=gobjects(numel(ids),1);for j=1:numel(ids),h(j)=plot(ax,nan,nan,'-','Color',colors(j,:),'LineWidth',1.0+.4*(j==numel(ids)));end;axis(ax,'off');legend(ax,h,labels,'Location','northwest','FontSize',7);text(ax,.05,.04,'Solid: complete process; dashed: incomplete process.','Units','normalized','FontSize',6);
  case 20
   gridmetrics(T,["PlanningTime_s","Length_m"],["Planning time (s)","Accepted path length (m)"],["S0","S1","S2","N1","N2"],ids,labels,colors,false);
  case 6
   tiledlayout(3,1,'TileSpacing','compact','Padding','compact');
   for ww=widths
    ax=nexttile;hold(ax,'on');maps=["S0","S1","S2","N1","N2"];
    for i=1:5,for j=1:numel(ids)
     g=T(string(T.Map)==maps(i)&string(T.ID)==ids(j)&T.Width_m==ww,:);den=height(g);passed=sum(truth(g.FullPassed));
     if den,col=[1,.94,.94]+(passed/den)*([.82,.94,.84]-[1,.94,.94]);else,col=[.9,.9,.9];end
     patch(ax,[j-.5,j+.5,j+.5,j-.5],[i-.5,i-.5,i+.5,i+.5],col,'EdgeColor','w');text(ax,j,i-.13,sprintf('%d/%d',passed,den),'HorizontalAlignment','center');
     if ismember('OutcomeClass',g.Properties.VariableNames),s=sum(g.OutcomeClass=="no_planning_path");b=sum(g.OutcomeClass=="budget_exceeded");c=sum(g.OutcomeClass=="observed_collision");o=den-passed-s-b-c;text(ax,j,i+.19,sprintf('S%d B%d C%d O%d',s,b,c,o),'HorizontalAlignment','center','FontSize',6);end
    end,end
    ax.YDir='reverse';ax.YTick=1:5;ax.YTickLabel=maps;ax.XTick=1:numel(ids);ax.XTickLabel=labels;ax.XTickLabelRotation=20;xlim(ax,[.5,numel(ids)+.5]);ylim(ax,[.5,5.5]);title(ax,sprintf('W=%.1f m: passed/executed; S search, B budget, C collision, O other',ww),'FontSize',7);
   end
  case 7
   gridmetrics(T,["PlanningTime_s","LoggedSearchWork","Length_m"],["Planning time (s)","Logged search work (see scope)","Accepted length (m)"],["S0","S1","S2","N1","N2"],ids,labels,colors,false);
  case 8
   gridmetrics(U,["MeanOffset_m","Hausdorff_est_m","LengthDelta_m"],["Mean arc-aligned offset (m)","Bidirectional Hausdorff (m)","Length change vs S0 (m)"],["S1","S2","N1","N2"],ids,labels,colors,false);
  case 9
   tiledlayout(5,2,'TileSpacing','compact','Padding','compact');
   for map=["S0","S1","S2","N1","N2"]
    g=T(string(T.Map)==map,:);safetyconfig(nexttile,g,'PlanClearanceLB_m',ids,labels,colors,.17,map+" planned clearance LB (m)");safetyconfig(nexttile,g,'TrackClearanceLB_m',ids,labels,colors,.15,map+" actual clearance LB (m)");
   end
  case 10
   gridmetrics(T,["AddedPlanLB_m","AddedTrackLB_m"],["Added-obstacle plan clearance LB (m)","Added-obstacle tracking clearance LB (m)"],["N1","N2"],ids,labels,colors,true);
  case 11
   gridmetrics(T,["RMSLateral_m","MaxLateral_m","TrackEndpointPositionError_m"],["RMS lateral error (mm)","Max lateral error (mm)","Terminal position error (mm)"],["S0","S1","S2","N1","N2"],ids,labels,colors,false,1000);
  case 12
   tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
   for metric=1:3,for map=["N1","N2"]
    ax=nexttile;hold(ax,'on');count=0;
    if metric==1,yl='Lateral error (mm)';elseif metric==2,yl='Heading error (deg)';else,yl='Position error (mm)';end
    for j=1:numel(ids)
     c=findcase(C,map,ids(j),w);if isempty(c)||isempty(c.Actual)||isempty(c.TrackReference),continue;end
     a=c.Actual;r=c.TrackReference;if size(a,1)~=size(r,1),continue;end
     if metric==1,y=1000*(-sin(r(:,4)).*(a(:,2)-r(:,2))+cos(r(:,4)).*(a(:,3)-r(:,3)));yl='Lateral error (mm)';
     elseif metric==2,y=180/pi*atan2(sin(a(:,4)-r(:,4)),cos(a(:,4)-r(:,4)));yl='Heading error (deg)';
     else,y=1000*hypot(a(:,2)-r(:,2),a(:,3)-r(:,3));yl='Position error (mm)';end
     plot(ax,a(:,1),y,'Color',colors(j,:),'DisplayName',labels(j));count=count+1;
    end
    if count==0,text(ax,.5,.5,'No actual closed-loop record','HorizontalAlignment','center');end
    xlabel(ax,'Actual time (s)');ylabel(ax,yl);title(ax,sprintf('%s, W=%.1f m, repeat 1',map,w));grid(ax,'on');if count,legend(ax,'Location','best','FontSize',6);end
   end,end
  case 13
   gridmetrics(T,["GearSwitches","StationarySteeringSegments","Duration_s"],["Gear changes","Stationary steering events","Reference execution time (s)"],["S0","S1","S2","N1","N2"],ids,labels,colors,false);
  case 14
   tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
   safetyscatter(nexttile,T,'PlanMaxStoredCurvature',ids,labels,colors,tan(deg2rad(35))/2.5,'Maximum absolute curvature (1/m)');
   safetyscatter(nexttile,T,'PlanMaxMovingCurvatureRate',ids,labels,colors,.8,'Maximum moving curvature rate (1/m^2)');
  case 15
   tiledlayout(2,2,'TileSpacing','compact','Padding','compact');titles={'Raw physical features','Normalized features','Risk-polarized features','Transported features'};fields={'riskFeatureVector','normalized','polarized','transported'};
   symbols={'d_{min}','\mu_d','|\kappa|_{max}','|\kappa_s|_{max}','N_g','e_b','W','N_e'};
   for i=1:4
    ax=nexttile;hold(ax,'on');vals=nan(8,3);maps=["S0","N1","N2"];
    for j=1:3,c=findcase(C,maps(j),"B00",5.5);if isempty(c),continue;end;r=c.Native;if i==1&&isfield(r,fields{i}),vals(:,j)=r.(fields{i})(:);elseif i>1&&isfield(r,'transport')&&isfield(r.transport,fields{i}),vals(:,j)=r.transport.(fields{i})(:);end;end
    bar(ax,vals);ax.XTick=1:8;ax.XTickLabel=symbols;ax.XTickLabelRotation=35;title(ax,titles{i});legend(ax,maps,'Location','best','FontSize',6);if i>1,ylim(ax,[0,1]);ylabel(ax,'Dimensionless feature');else,ylabel(ax,'Raw values; units differ by feature');end
   end
  case 16
   tiledlayout(2,3,'TileSpacing','compact','Padding','compact');ax=nexttile;hold(ax,'on');maps=["S0","S1","S2","N1","N2"];press=nan(4,5);
   for i=1:5,c=findcase(C,maps(i),"B00",5.5);if ~isempty(c)&&isfield(c.Native,'supervisor'),p=c.Native.supervisor.pressures;press(:,i)=p([1,4,2,3]);end;end
   bar(ax,press);ax.XTick=1:4;ax.XTickLabel={'Front','Rear','Left','Right'};ylabel(ax,'Dimensionless pressure');title(ax,'Directional pressure');legend(ax,maps,'Location','best','FontSize',6);
   params={'wRisk','bSafe','kappaMax','etaMax','vMax'};units={'Risk weight','Safety-margin parameter (m)','Curvature bound parameter (1/m)','Curvature-rate parameter (1/m^2)','Speed parameter (m/s)'};
   for j=1:5,ax=nexttile;vals=nan(5,2);for i=1:5,c=findcase(C,maps(i),"B00",5.5);if ~isempty(c)&&isfield(c.Native,'supervisor'),s=c.Native.supervisor;vals(i,:)=[s.before.(params{j}),s.after.(params{j})];end;end;bar(ax,vals);ax.XTick=1:5;ax.XTickLabel=maps;title(ax,units{j});legend(ax,{'Before supervision','After supervision'},'FontSize',6,'Location','best');end
  case 17
   tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
   for map=["N1","N2"]
    c=findcase(C,map,"B00",5.5);md=findmap(M,map,5.5);
    for zoom=1:2
     ax=nexttile;drawcase(ax,md,c,colors(end,:),false);hold(ax,'on');status='QP not reached';
     if ~isempty(c)&&isfield(c.Native,'qp'),q=c.Native.qp;drawqp(ax,q);status=string(q.status);title(ax,map+": "+status,'Interpreter','none','FontSize',7);if isfield(q,'solverSuccess'),text(ax,.02,.94,sprintf('solver=%d, accepted=%d, fallback=%d',q.solverSuccess,q.candidateAccepted,q.fallbackUsed),'Units','normalized','FontSize',6);end;end
     if zoom==2,b=md.NewRectangles;if ~isempty(b),center=[mean(b(1,[1,3])),mean(b(1,[2,4]))];xlim(ax,center(1)+[-3,3]);ylim(ax,center(2)+[-3,3]);end;end
     text(ax,.02,.06,'QP proposal envelope; not a safety certificate','Units','normalized','FontSize',6,'VerticalAlignment','bottom','BackgroundColor','w');
    end
   end
  case 18
   tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
   for map=["N1","N2"],for ww=widths
    ax=nexttile;hold(ax,'on');for j=1:numel(ids)
     g=U(string(U.Map)==map&string(U.ID)==ids(j)&U.Width_m==ww,:);a=numcol(g,'CounterfactualFullLB_m');b=numcol(g,'ActualFullLB_m');
     if ismember('EligibleS0Baseline',g.Properties.VariableNames),keep=truth(g.EligibleS0Baseline);g=g(keep,:);a=a(keep);b=b(keep);end
     for k=1:height(g)
      x=j+(k/(height(g)+1)-.5)*.25;
      if isfinite(a(k))&&isfinite(b(k)),plot(ax,[x-.12,x+.12],[a(k),b(k)],'-o','Color',colors(j,:),'MarkerSize',2);
      elseif isfinite(a(k)),plot(ax,x-.12,a(k),'x','Color',colors(j,:),'MarkerSize',4);
      elseif isfinite(b(k)),plot(ax,x+.12,b(k),'+','Color',colors(j,:),'MarkerSize',4);end
     end
    end;yline(ax,.15,'k--');ax.XTick=1:numel(ids);ax.XTickLabel=labels;ax.XTickLabelRotation=35;ylabel(ax,'Full-map body clearance LB (m)');title(ax,sprintf('%s, W=%.1f: left S0 / right new',map,ww),'FontSize',7);grid(ax,'on');
   end,end
 end
 % Panel titles and external figure captions carry the context. A long overall
 % layout title overlaps equal-aspect axes in R2023b; never export that overlap.
 layouts=findall(fig,'-isa','matlab.graphics.layout.TiledChartLayout');assert(~isempty(layouts),'Publication:MissingLayout');layouts(1).Padding='loose';
 if ~D.CompleteBatch
  allaxes=findall(fig,'Type','axes');
  for a=1:numel(allaxes),t=allaxes(a).Title.String;if ischar(t)&&~isempty(t),title(allaxes(a),sprintf('SELFTEST %d/%d: %s',D.ExecutedTasks,D.ExpectedTasks,t),'FontSize',6,'Interpreter','none');end;end
 end
 drawnow;savefig(fig,fullfile(root,[stem '.fig']));exportgraphics(fig,fullfile(root,[stem '.png']),'Resolution',600);exportgraphics(fig,fullfile(root,[stem '.pdf']),'ContentType','vector');close(fig);
 reopened=openfig(fullfile(root,[stem '.fig']),'invisible');axesObjects=findall(reopened,'Type','axes');assert(~isempty(axesObjects));for k=1:numel(axesObjects),assert(isgraphics(axesObjects(k)));end;objects=findall(reopened);images=numel(findall(reopened,'Type','image'));assert(images==0,'Publication:RasterFIG','Unexpected raster figure content');qa{end+1}=struct('Figure',stem,'Reopened',true,'EditableObjects',numel(objects),'Axes',numel(axesObjects),'Lines',numel(findall(reopened,'Type','line')),'Patches',numel(findall(reopened,'Type','patch')),'Errorbars',numel(findall(reopened,'Type','errorbar')),'Bars',numel(findall(reopened,'Type','bar')),'RasterImages',images,'Phase',D.Phase,'RepresentativeRepeat',1);close(reopened);
end
fid=fopen(fullfile(root,'MATLAB_Figure_QA.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(qa));fclose(fid);fprintf('PUBLICATION_FIGURE_VERIFIED %s versions=%d\n',D.FigureName,numel(qa));
end
function v=cells(x)
if iscell(x),v=x;elseif isstruct(x),v=num2cell(x);else,v={};end
v=v(:);
end
function md=findmap(M,map,w)
md=[];for i=1:numel(M),if string(M{i}.Map)==map&&M{i}.Width_m==w,md=M{i};return;end;end;assert(~isempty(md));
end
function c=findcase(C,map,id,w)
c=[];for i=1:numel(C),if string(C{i}.Map)==map&&string(C{i}.ID)==id&&C{i}.Width_m==w,c=C{i};return;end;end
end
function t=casetitle(c,map,id,w)
t=sprintf('%s %s W=%.1f',map,id,w);if isempty(c),t=[t ' NOT EXECUTED'];elseif ~truth(c.Metrics.FullPassed),t=[t ' FAILED'];end
end
function drawmap(ax,m)
hold(ax,'on');a=m.OriginalBoundary;for k=1:size(a,1),plot(ax,a(k,[1,3]),a(k,[2,4]),'-','Color',[.3,.3,.3]);end
a=m.HistoricalAdded;for k=1:size(a,1),plot(ax,a(k,[1,3]),a(k,[2,4]),'-','Color',[.6,.3,.1],'LineWidth',1.7);end
b=m.NewRectangles;for k=1:size(b,1),patch(ax,b(k,[1,3,3,1]),b(k,[2,2,4,4]),[1,.7,.25],'EdgeColor',[.7,.2,0]);end
axis(ax,'equal');if isfield(m,'PlotBounds'),xlim(ax,m.PlotBounds(1:2));ylim(ax,m.PlotBounds(3:4));else,xlim(ax,[-12,12]);ylim(ax,[-6.5,m.Width_m+.7]);end;xlabel(ax,'x (m)');ylabel(ax,'y (m)');box(ax,'on');grid(ax,'on');
end
function drawcase(ax,md,c,col,snapshots)
drawmap(ax,md);if isempty(c),text(ax,-10,-3,'NOT EXECUTED');return;end
p=c.Accepted;a=c.Actual;r=c.Raw;
if ~isempty(r),plot(ax,r(:,1),r(:,2),':','Color',[.55,.55,.55]);end
if ~isempty(p),plot(ax,p(:,1),p(:,2),'-','Color',col,'LineWidth',1.3);if size(p,2)>=4,k=find(diff(p(:,4))~=0);plot(ax,p(k,1),p(k,2),'kx','MarkerSize',3);end;end
if ~isempty(a),plot(ax,a(:,2),a(:,3),'--','Color',[.85,0,.5],'LineWidth',.8);end
plot(ax,md.qStart(1),md.qStart(2),'go','MarkerSize',3,'MarkerFaceColor','g');plot(ax,md.qGoal(1),md.qGoal(2),'kp','MarkerSize',5);
if snapshots&&~isempty(p)
 for k=unique(round(linspace(1,size(p,1),7))),body(ax,p(k,1:3),[.7,.7,.8]);end
 obs=md.obstacles;best=inf;index=1;
 for k=1:size(p,1),d=sampledistance(p(k,1:3),obs,md.NewRectangles);if d<best,best=d;index=k;end;end
 pose=p(index,1:3);if isfield(c,'Certificates')&&isfield(c.Certificates,'Plan')&&isfield(c.Certificates.Plan,'Pose')&&numel(c.Certificates.Plan.Pose)==3,pose=c.Certificates.Plan.Pose(:)';end
 body(ax,pose,[.85,0,0]);plot(ax,pose(1),pose(2),'r.');
 gap_witness(ax,pose,obs,md.NewRectangles,[.85,0,0]);
 if ~isempty(a)
  for k=unique(round(linspace(1,size(a,1),4))),body(ax,a(k,2:4),[.86,.72,.8]);end
  if isfield(c,'Certificates')&&isfield(c.Certificates,'Tracking')&&isfield(c.Certificates.Tracking,'Pose')&&numel(c.Certificates.Tracking.Pose)==3
   pose=c.Certificates.Tracking.Pose(:)';body(ax,pose,[.85,0,.5]);gap_witness(ax,pose,obs,md.NewRectangles,[.85,0,.5]);
  end
 end
end
end
function body(ax,q,col)
v=[3.44,.958;3.44,-.958;-1.015,-.958;-1.015,.958;3.44,.958];r=[cos(q(3)),-sin(q(3));sin(q(3)),cos(q(3))];v=v*r'+q(1:2);plot(ax,v(:,1),v(:,2),'-','Color',col,'LineWidth',.5);
end
function d=sampledistance(q,obs,boxes)
% Rectangle/segment separation including filled-box containment; plotting only.
c=cos(q(3));s=sin(q(3));r=[c,-s;s,c];a=(obs(:,1:2)-q(1:2))*r;b=(obs(:,3:4)-q(1:2))*r;lo=[-1.015,-.958];hi=[3.44,.958];v=b-a;tl=zeros(size(a,1),1);th=ones(size(a,1),1);ok=true(size(tl));
for j=1:2,parallel=abs(v(:,j))<1e-12;ok=ok&~(parallel&(a(:,j)<lo(j)|a(:,j)>hi(j)));den=v(:,j);den(parallel)=1;x=(lo(j)-a(:,j))./den;y=(hi(j)-a(:,j))./den;l=min(x,y);h=max(x,y);l(parallel)=-inf;h(parallel)=inf;tl=max(tl,l);th=min(th,h);end
if any(ok&tl<=th),d=0;return;end
if ~isempty(boxes)&&any(q(1)>=boxes(:,1)&q(1)<=boxes(:,3)&q(2)>=boxes(:,2)&q(2)<=boxes(:,4)),d=0;return;end
z=[a;b];e=max(max(lo-z,z-hi),0);d=min(hypot(e(:,1),e(:,2)));corn=[lo;hi;lo(1),hi(2);hi(1),lo(2)];for k=1:4,t=max(0,min(1,sum((corn(k,:)-a).*v,2)./max(sum(v.^2,2),1e-20)));e=corn(k,:)-(a+t.*v);d=min(d,min(hypot(e(:,1),e(:,2))));end
end
function gap_witness(ax,q,obs,boxes,col)
if sampledistance(q,obs,boxes)==0,return;end
v=[3.44,.958;3.44,-.958;-1.015,-.958;-1.015,.958];r=[cos(q(3)),-sin(q(3));sin(q(3)),cos(q(3))];v=v*r'+q(1:2);best=inf;pair=[];
for i=1:4
 a=v(i,:);b=v(mod(i,4)+1,:);
 for j=1:size(obs,1)
  c=obs(j,1:2);d=obs(j,3:4);
  for x=[a;b]'
   x=x';t=max(0,min(1,dot(x-c,d-c)/max(dot(d-c,d-c),eps)));y=c+t*(d-c);dist=norm(x-y);if dist<best,best=dist;pair=[x;y];end
  end
  for x=[c;d]'
   x=x';t=max(0,min(1,dot(x-a,b-a)/max(dot(b-a,b-a),eps)));y=a+t*(b-a);dist=norm(x-y);if dist<best,best=dist;pair=[x;y];end
  end
 end
end
if ~isempty(pair),plot(ax,pair(:,1),pair(:,2),'-o','Color',col,'MarkerSize',2,'LineWidth',1.2);end
end
function gridmetrics(T,metrics,ylabs,maps,ids,labels,colors,safety,scale)
if nargin<9,scale=1;end;tiledlayout(numel(maps),numel(metrics),'TileSpacing','compact','Padding','compact');widths=[4.5,5.5,6.5];markers={'o','s','^'};
for map=maps,for k=1:numel(metrics)
 ax=nexttile;hold(ax,'on');count=0;
 for j=1:numel(ids),for v=1:3
  if isempty(T),continue;end;g=T(string(T.Map)==map&string(T.ID)==ids(j)&T.Width_m==widths(v),:);
  if ismember(metrics(k),["Length_m","GearSwitches","StationarySteeringSegments","PlanMaxStoredCurvature","PlanMaxMovingCurvatureRate"])&&ismember('PlanStageAccepted',g.Properties.VariableNames),g=g(truth(g.PlanStageAccepted),:);end
  if metrics(k)=="Duration_s"&&ismember('TimePassed',g.Properties.VariableNames),g=g(truth(g.TimePassed),:);end
  if ismember(metrics(k),["MeanOffset_m","Hausdorff_est_m","LengthDelta_m"])&&ismember('AcceptedPair',g.Properties.VariableNames),g=g(truth(g.AcceptedPair),:);end
  z=numcol(g,metrics(k))*scale;z=z(isfinite(z));if isempty(z),continue;end
  x=j+(v-2)*.2;sd=std(z,0);if numel(z)>1,errorbar(ax,x,mean(z),sd,'Color',colors(j,:),'CapSize',3);end
  plot(ax,x,mean(z),markers{v},'Color',colors(j,:),'MarkerFaceColor',colors(j,:),'MarkerSize',3);count=count+1;
 end,end
 if ~count,text(ax,.5,.5,'No eligible observations','Units','normalized','HorizontalAlignment','center');end
 if safety,yline(ax,.15,'k--');end
 ax.XTick=1:numel(ids);ax.XTickLabel=ids;ax.XTickLabelRotation=25;ax.FontSize=7;xlim(ax,[.5,numel(ids)+.5]);ylabel(ax,ylabs(k));title(ax,map);grid(ax,'on');
 if map==maps(1)&&k==1,h=gobjects(3,1);for j=1:3,h(j)=plot(ax,nan,nan,['k' markers{j}]);end;legend(ax,h,{'W=4.5 m','W=5.5 m','W=6.5 m'},'FontSize',6,'Location','best');end
end,end
end
function safetyscatter(ax,T,metric,ids,labels,colors,threshold,ylab)
hold(ax,'on');for j=1:numel(ids),g=T(string(T.ID)==ids(j),:);z=numcol(g,metric);z=z(isfinite(z));if isempty(z),continue;end;x=j+linspace(-.22,.22,numel(z))';plot(ax,x,z,'.','Color',colors(j,:),'MarkerSize',4);plot(ax,j,min(z),'kv','MarkerSize',5);end
yline(ax,threshold,'k--',sprintf('threshold %.5g',threshold),'LabelHorizontalAlignment','left');ax.XTick=1:numel(ids);ax.XTickLabel=labels;ax.XTickLabelRotation=20;ylabel(ax,ylab);xlim(ax,[.5,numel(ids)+.5]);grid(ax,'on');
if strcmp(metric,'PlanClearanceLB_m'),yline(ax,.15,'k:','physical 0.15 m','LabelHorizontalAlignment','right');end
end
function safetyconfig(ax,T,metric,ids,labels,colors,threshold,ylab)
hold(ax,'on');widths=[4.5,5.5,6.5];markers={'o','s','^'};
observed=0;
for j=1:numel(ids),for v=1:3
 g=T(string(T.ID)==ids(j)&T.Width_m==widths(v),:);z=numcol(g,metric);z=z(isfinite(z));if isempty(z),continue;end
 x=j+(v-2)*.22+linspace(-.06,.06,numel(z))';plot(ax,x,z,markers{v},'Color',colors(j,:),'MarkerSize',2);plot(ax,j+(v-2)*.22,min(z),'kv','MarkerSize',4);
 observed=observed+numel(z);
end,end
yline(ax,.15,'k--');if threshold==.17,yline(ax,.17,'k:');end
if observed==0,text(ax,.5,.5,'No available observations','Units','normalized','HorizontalAlignment','center');end
ax.XTick=1:numel(ids);ax.XTickLabel=ids;ax.XTickLabelRotation=25;ax.FontSize=7;xlim(ax,[.5,numel(ids)+.5]);ylabel(ax,'Full-body clearance LB (m)');title(ax,ylab,'FontSize',7);grid(ax,'on');
end
function z=numcol(T,name)
if ~ismember(char(name),T.Properties.VariableNames),z=nan(height(T),1);else,z=T.(char(name));if ~isnumeric(z),z=str2double(string(z));end;end
end
function x=truth(v)
x=ismember(lower(string(v)),["true","1"]);
end
function drawqp(ax,q)
if isfield(q,'segmentResults'),v=cells(q.segmentResults);for k=1:numel(v),drawqp(ax,v{k});end;end
if isfield(q,'observedEnvelope')
 e=q.observedEnvelope;p=e.path;b=e.b(:);N=size(p,1);width=(b(1:4:4*N)+b(2:4:4*N))/2;forward=(b(3:4:4*N)+b(4:4:4*N))/2;
 for j=1:3:size(p,1),normal=[-sin(p(j,3)),cos(p(j,3))];tangent=[cos(p(j,3)),sin(p(j,3))];n=normal*width(j);t=tangent*forward(j);v=p(j,1:2)+[n+t;n-t;-n-t;-n+t;n+t];plot(ax,v(:,1),v(:,2),'-','Color',[.2,.7,.8],'LineWidth',.4);end
end
if isfield(q,'observedCandidate'),p=q.observedCandidate;plot(ax,p(:,1),p(:,2),'-.','Color',[.4,.2,.8]);end
end
