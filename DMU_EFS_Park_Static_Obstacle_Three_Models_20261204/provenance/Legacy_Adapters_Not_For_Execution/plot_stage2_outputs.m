function plot_stage2_outputs(batch)
% Same renderer for future real batches and explicitly labelled self-test fixtures.
root=fileparts(mfilename('fullpath'));if nargin<1,batch=fullfile(root,'selftest');end
D=load(fullfile(batch,'plot_data.mat'));C=ascell(D.Cases);out=fullfile(batch,'figures');if ~isfolder(out),mkdir(out);end
qa={};ids={'B03','B04','B05','B07','B08','B13','B00'};colors=[0 114 178;230 115 25;0 145 95;139 75 169;0 155 175;150 110 20;145 28 46]/255;
for name={'N1','N2'}
 for width=[4.5 5.5 6.5]
  indices=find(cellfun(@(c)strcmp(c.Map,name{1})&&c.Width==width,C));if isempty(indices),continue;end
  chosen=[];
  for id=ids
   for k=indices(:)'
    c=C{k};if strcmp(c.ID,id{1})&&c.Replicate==1&&~isempty(c.Raw)&&~isempty(c.Accepted)&&~isempty(c.Actual)&&c.Metrics.PlanStageAccepted,chosen=k;break;end
   end
   if ~isempty(chosen),break;end
  end
  if isempty(chosen),chosen=indices(1);end
  c=C{chosen};f=figure('Visible','off','Color','w','Units','centimeters','Position',[1 1 25 13]);tl=tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');ax=nexttile(tl);hold(ax,'on');drawmap(ax,c.MapDef);handles=gobjects(0);labels={};
  handles(end+1)=plot(ax,nan,nan,'-','Color',[.2 .2 .2]);labels{end+1}='Original parking boundary';
  if ~isempty(c.MapDef.HistoricalAdded),handles(end+1)=plot(ax,nan,nan,'-','Color',[.8 .2 .1]);labels{end+1}='Historical added segments';end
  if ~isempty(c.MapDef.NewRectangles),handles(end+1)=patch(ax,nan,nan,[.9 .65 .25]);labels{end+1}='New solid rectangle';end
  if ~isempty(c.Raw),handles(end+1)=plot(ax,c.Raw(:,1),c.Raw(:,2),':','Color',[.45 .45 .45],'LineWidth',1.1);labels{end+1}='Native raw path';end
  if ~isempty(c.NativeFinal),handles(end+1)=plot(ax,c.NativeFinal(:,1),c.NativeFinal(:,2),'--','Color',[0 .45 .7],'LineWidth',1);labels{end+1}='Native final path';end
  if ~isempty(c.Accepted)
   color=[0 .55 .3];label='Accepted planning path';if ~c.Metrics.PlanStageAccepted,color=[.8 .35 .1];label='Rejected public physical candidate';end
   handles(end+1)=plot(ax,c.Accepted(:,1),c.Accepted(:,2),'-','Color',color,'LineWidth',1.3);labels{end+1}=label;
  end
  if ~isempty(c.Actual)
   handles(end+1)=plot(ax,c.Actual(:,2),c.Actual(:,3),'-','Color',[.65 .1 .4],'LineWidth',1);labels{end+1}='Saved actual closed-loop path';
   ix=round(linspace(1,size(c.Actual,1),8));shifts=find(diff(c.Actual(:,12))~=0)+1;[~,turn]=max(abs(c.Actual(:,6)));[~,near]=min(c.TrackCurve);ix=unique([ix(:);shifts(:);turn;near]);for k=ix',body(ax,c.Actual(k,2:4),[.45 .45 .55],.25);end
  end
  if ~isempty(c.Accepted),start=c.Accepted(1,1:2);else,start=c.MapDef.qStart(1:2);end
  handles(end+1)=plot(ax,start(1),start(2),'go','MarkerFaceColor','g','MarkerSize',4);labels{end+1}='Start';g=c.MapDef.qGoal;handles(end+1)=plot(ax,g(1),g(2),'kp','MarkerSize',6);labels{end+1}='Goal';
  cert=c.Certificates.Tracking;if isempty(cert.Pose),cert=c.Certificates.Plan;end
  if ~isempty(cert.Pose)
   pose=cert.Pose(:)';poly=body(ax,pose,[.85 0 0],1);[a,b]=nearest(poly,c.MapDef.obstacles,c.MapDef.NewRectangles);handles(end+1)=plot(ax,[a(1) b(1)],[a(2) b(2)],'r*-','LineWidth',1.5,'MarkerSize',5);labels{end+1}='Minimum-clearance witness';
  end
  extent=zeros(0,3);if ~isempty(c.Raw),extent=[extent;c.Raw(:,1:3)];end;if ~isempty(c.NativeFinal),extent=[extent;c.NativeFinal(:,1:3)];end;if ~isempty(c.Accepted),extent=[extent;c.Accepted(:,1:3)];end;if ~isempty(c.Actual),extent=[extent;c.Actual(:,2:4)];end
  if ~isempty(extent),rho=hypot(3.44,.958);xlim(ax,[min([c.MapDef.bounds(1);extent(:,1)-rho])-.2 max([c.MapDef.bounds(2);extent(:,1)+rho])+.2]);ylim(ax,[min([c.MapDef.bounds(3);extent(:,2)-rho])-.2 max([c.MapDef.bounds(4);extent(:,2)+rho])+.2]);end
  legend(ax,handles,labels,'Location','southoutside','FontSize',6.5,'NumColumns',2);title(ax,sprintf('%s %s, W=%.1f, rep=%d',c.Map,c.ID,c.Width,c.Replicate),'FontSize',9);
  ax=nexttile(tl);hold(ax,'on');
  if ~isempty(c.PlanCurve),s=[0;cumsum(vecnorm(diff(c.Accepted(:,1:2)),2,2))];plot(ax,s/max(s(end),eps),c.PlanCurve,'Color',[0 .55 .3],'DisplayName','Planning samples','LineWidth',1);end
  if ~isempty(c.TrackCurve),s=[0;cumsum(vecnorm(diff(c.Actual(:,2:3)),2,2))];plot(ax,s/max(s(end),eps),c.TrackCurve,'Color',[.65 .1 .4],'DisplayName','Actual tracking samples','LineWidth',1);end
  yline(ax,.15,'k--','DisplayName','0.15 m physical threshold');yline(ax,.17,':','Color',[.2 .5 .2],'DisplayName','0.17 m planning threshold');xlabel(ax,'Normalized cumulative distance');ylabel(ax,'Complete-body clearance (m)');grid(ax,'on');legend(ax,'Location','best','FontSize',7);
  title(ax,sprintf('Plan LB %.5f m; track LB %.5f m',c.Metrics.PlanClearanceLB_m,c.Metrics.TrackClearanceLB_m),'FontSize',8);
  if strcmp(c.Origin,'HISTORICAL_FIXTURE_COUNTERFACTUAL'),caption='SELF-TEST: historical source trajectories on new geometry; NOT a new experiment';else,caption=sprintf('%s measured execution; complete pass=%d; %s',c.Phase,c.Metrics.FullPassed,c.Metrics.Reason);end
  annotation(f,'textbox',[.02 .005 .96 .045],'String',caption,'EdgeColor','none','FontSize',7,'HorizontalAlignment','center');
  info=savecheck(f,out,sprintf('Process_%s_W%02d_%s_rep%03d',c.Map,round(width*10),c.ID,c.Replicate));info.FullStageDataAvailable=~isempty(c.Raw)&&~isempty(c.NativeFinal)&&~isempty(c.Accepted)&&~isempty(c.Actual);info.Origin=c.Origin;qa{end+1}=info;
 end
end
if isfield(D,'Summary')
 S=ascell(D.Summary);mapids={'S0','S1','S2','N1','N2'};
 active=mapids(cellfun(@(m)any(cellfun(@(s)strcmp(s.Map,m),S)),mapids));
 fields={'FullProcessRate','CompleteLength_m_Mean','PlanningTime_s_Mean','PlanClearanceLB_m_Mean','TrackClearanceLB_m_Mean'};units={'Complete-process success rate','Length, complete cases (m)','Native planning time, all executed (s)','Planning clearance LB (m)','Tracking clearance LB (m)'};
 for mode=1:numel(fields)
  f=figure('Visible','off','Color','w','Units','centimeters','Position',[1 1 24 6*numel(active)]);tl=tiledlayout(f,numel(active),3,'TileSpacing','compact','Padding','compact');
  for mi=1:numel(active)
   for wi=1:3
    widths=[4.5 5.5 6.5];ax=nexttile(tl);hold(ax,'on');
    for k=1:7
     row=[];for j=1:numel(S),if strcmp(S{j}.Map,active{mi})&&strcmp(S{j}.ID,ids{k})&&S{j}.Width_m==widths(wi),row=S{j};break;end;end
     if ~isempty(row)&&isfinite(row.(fields{mode})),plot(ax,k,row.(fields{mode}),'o','Color',colors(k,:),'LineWidth',1,'MarkerSize',4);end
    end
    xticks(ax,1:7);xticklabels(ax,ids);xlim(ax,[.5 7.5]);grid(ax,'on');title(ax,sprintf('%s, W=%.1f m',active{mi},widths(wi)));if wi==1,ylabel(ax,units{mode});end
    if mode==1,ylim(ax,[0 1]);end
    if mode==4,yline(ax,.17,'k--');end
    if mode==5,yline(ax,.15,'k--');end
   end
  end
  qa{end+1}=savecheck(f,out,sprintf('Summary_%s',fields{mode}));
 end
 f=figure('Visible','off','Color','w','Units','centimeters','Position',[1 1 24 6*numel(active)]);tl=tiledlayout(f,numel(active),3,'TileSpacing','compact','Padding','compact');
 for mi=1:numel(active)
  for width=[4.5 5.5 6.5]
   ax=nexttile(tl);hold(ax,'on');map=[];
   for k=1:numel(C),if strcmp(C{k}.Map,active{mi})&&C{k}.Width==width,map=C{k}.MapDef;break;end;end
   if ~isempty(map),drawmap(ax,map);end
   h=gobjects(0);labels={};
   for id=1:7
    for k=1:numel(C),c=C{k};if strcmp(c.Map,active{mi})&&c.Width==width&&strcmp(c.ID,ids{id})&&c.Replicate==1&&~isempty(c.Accepted),h(end+1)=plot(ax,c.Accepted(:,1),c.Accepted(:,2),'Color',colors(id,:),'LineWidth',1);labels{end+1}=ids{id};break;end;end
   end
   title(ax,sprintf('%s, W=%.1f m, fixed rep 1',active{mi},width));if ~isempty(h),legend(ax,h,labels,'FontSize',6,'Location','best');end
  end
 end
 qa{end+1}=savecheck(f,out,'Seven_Model_Physical_Candidate_Paths');
end
fid=fopen(fullfile(batch,'figure_QA.json'),'w');fprintf(fid,'%s',jsonencode(qa));fclose(fid);fprintf('OUTPUT_FIGURES_VERIFIED %d\n',numel(qa));
end
function c=ascell(x),if iscell(x),c=x(:);else,c=num2cell(x(:));end;end
function drawmap(ax,m)
for k=1:size(m.obstacles,1),o=m.obstacles(k,:);color=[.2 .2 .2];if k>6,color=[.8 .2 .1];end;plot(ax,o([1 3]),o([2 4]),'Color',color,'LineWidth',.8,'HandleVisibility','off');end
box=m.NewRectangles;for k=1:size(box,1),b=box(k,:);rectangle(ax,'Position',[b(1) b(2) b(3)-b(1) b(4)-b(2)],'FaceColor',[.9 .65 .25],'EdgeColor',[.7 .2 .1]);end
axis(ax,'equal');rho=hypot(3.44,.958);xlim(ax,[m.bounds(1)-rho m.bounds(2)+rho]);ylim(ax,[m.bounds(3)-rho m.bounds(4)+rho]);xlabel(ax,'x (m)');ylabel(ax,'y (m)');grid(ax,'on');
end
function pts=body(ax,q,color,lw)
p=[3.44 .958;3.44 -.958;-1.015 -.958;-1.015 .958];rot=[cos(q(3)) -sin(q(3));sin(q(3)) cos(q(3))];pts=p*rot'+q(1:2);plot(ax,pts([1:4 1],1),pts([1:4 1],2),'Color',color,'LineWidth',lw,'HandleVisibility','off');
end
function [pa,pb]=nearest(poly,obs,boxes)
best=inf;pa=poly(1,:);pb=pa;
for j=1:size(obs,1)
 a=obs(j,1:2);b=obs(j,3:4);
 if inpolygon(a(1),a(2),poly(:,1),poly(:,2)),pa=a;pb=a;return;end
 for k=1:4
  u=poly(k,:);v=poly(mod(k,4)+1,:);cand=[u proj(u,a,b);v proj(v,a,b);proj(a,u,v) a;proj(b,u,v) b];
  den=cross2(v-u,b-a);if abs(den)>1e-14,t=cross2(a-u,b-a)/den;s=cross2(a-u,v-u)/den;if t>=0&&t<=1&&s>=0&&s<=1,pa=u+t*(v-u);pb=pa;return;end;end
  for ii=1:4,d=norm(cand(ii,1:2)-cand(ii,3:4));if d<best,best=d;pa=cand(ii,1:2);pb=cand(ii,3:4);end;end
 end
end
for k=1:size(boxes,1),b=boxes(k,:);in=poly(:,1)>=b(1)&poly(:,1)<=b(3)&poly(:,2)>=b(2)&poly(:,2)<=b(4);if any(in),pa=poly(find(in,1),:);pb=pa;return;end;end
end
function z=proj(p,a,b),d=b-a;t=max(0,min(1,dot(p-a,d)/max(dot(d,d),eps)));z=a+t*d;end
function z=cross2(a,b),z=a(1)*b(2)-a(2)*b(1);end
function q=savecheck(f,out,name)
o=findall(f,'-property','FontName');set(o,'FontName','Times New Roman');a=findall(f,'Type','axes');set(a,'FontSize',8,'LineWidth',.7);drawnow;savefig(f,fullfile(out,[name '.fig']));exportgraphics(f,fullfile(out,[name '.png']),'Resolution',600);exportgraphics(f,fullfile(out,[name '.pdf']),'ContentType','vector','BackgroundColor','white');close(f);
g=openfig(fullfile(out,[name '.fig']),'invisible');a=findall(g,'Type','axes');x=a(1).LineWidth;a(1).LineWidth=x+.1;assert(a(1).LineWidth==x+.1);close(g);q=struct('Name',name,'FIGEditable',true,'PNG_DPI',600,'PDFVectorRequested',true);
end
