function info=SA_plot(root)
% Standalone saved-data plotter. No planner/controller is called.
d=load(fullfile(root,'data','input.mat'));D=d.D;P=d.P;mode=char(d.mode);metric=char(d.metric);label=char(d.label);
f=figure('Color','w','Visible','off','Units','centimeters','Position',[2 2 18.2 20]);
set(f,'DefaultAxesFontName','Times New Roman','DefaultTextFontName','Times New Roman','DefaultAxesFontSize',9);
colors=[0 .447 .741;.85 .325 .098;.466 .674 .188;.494 .184 .556;.2 .2 .2];markers={'o','s','^','d','x'};
ids=P.id;meanings=P.meaning;defaults=P.default;designs=P.experiment;
if any(strcmp(mode,{'oat','stream_summary'}))
 if strcmp(mode,'oat'),selected=find(strcmp(designs,'oat'));tl=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');widthCount=3;
 else,selected=find(strcmp(designs,'stream'));tl=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');widthCount=1;set(f,'Position',[2 2 18.2 16]);end
 h=gobjects(0);
 for panel=1:numel(selected)
  j=selected(panel);ax=nexttile(tl);hold(ax,'on');
  for k=1:widthCount
   width=[4.5 5.5 6.5];if strcmp(mode,'oat'),widthText=num2str(width(k),'%.1f');else,widthText='all';end
   s=strcmp(D.Parameter,ids{j})&strcmp(D.Width_m,widthText);
   x=D.NormalizedValue(s);y=D.([metric '_Mean'])(s);sd=D.([metric '_SD'])(s);n=D.([metric '_N'])(s);[x,o]=sort(x);y=y(o);sd=sd(o);n=n(o);
   if strcmp(metric,'WorstCertifiedClearance_m'),y=D.WorstCertifiedClearance_m(s);y=y(o);sd=nan(size(y));end
   sd(n<2)=NaN;hh=plot(ax,x,y,['-' markers{k}],'Color',colors(k,:),'LineWidth',1.2,'MarkerSize',4);
   good=isfinite(sd)&isfinite(y);if any(good),errorbar(ax,x(good),y(good),sd(good),'LineStyle','none','Color',colors(k,:),'CapSize',4,'HandleVisibility','off');end
   if panel==1,h(end+1)=hh;end
  end
  xline(ax,1,':','Default','LabelVerticalAlignment','bottom','HandleVisibility','off');
  if strcmp(metric,'WorstCertifiedClearance_m'),yline(ax,.15,'r--','Safety threshold','LabelHorizontalAlignment','left','HandleVisibility','off');end
  xlabel(ax,'Parameter / default');ylabel(ax,label);title(ax,meanings{j},'Interpreter','none');grid(ax,'on');box(ax,'on');xlim(ax,[.45 1.55]);
 end
 if strcmp(mode,'oat'),lg=legend(h,{'4.5 m','5.5 m','6.5 m'},'Orientation','horizontal');lg.Layout.Tile='south';end
elseif strcmp(mode,'outcomes')
 set(f,'Position',[2 2 18.2 16]);selected=find(strcmp(designs,'oat'));tl=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
 for panel=1:numel(selected)
  j=selected(panel);ax=nexttile(tl);hold(ax,'on');values=sort(unique(D.Value(strcmp(D.Parameter,ids{j}))));
  for a=1:3
   widths=[4.5 5.5 6.5];
   for b=1:5
    ix=find(strcmp(D.Parameter,ids{j})&strcmp(D.Width_m,num2str(widths(a),'%.1f'))&abs(D.Value-values(b))<1e-10,1);
    if isempty(ix)||D.Actual_N(ix)==0,fill=[.9 .9 .9];txt='n.a.';else,rate=D.FullPassed(ix)/D.Actual_N(ix);fill=[1-.65*rate,1-.3*rate,1-.1*rate];txt=sprintf('%d/%d',D.FullPassed(ix),D.Actual_N(ix));end
    patch(ax,b+[-.48 .48 .48 -.48],a+[-.48 -.48 .48 .48],fill,'EdgeColor','w');text(ax,b,a,txt,'HorizontalAlignment','center','FontSize',8);
   end
  end
  set(ax,'XTick',1:5,'XTickLabel',compose('%.3g',values/defaults(j)),'YTick',1:3,'YTickLabel',{'4.5','5.5','6.5'},'YDir','normal');axis(ax,[.5 5.5 .5 3.5]);xlabel(ax,'Parameter / default');ylabel(ax,'Parking aisle width (m)');title(ax,meanings{j},'Interpreter','none');
  [~,defaultColumn]=min(abs(values-defaults(j)));plot(ax,defaultColumn+[-.49 .49 .49 -.49 -.49],[.51 .51 3.49 3.49 .51],'k:','LineWidth',1.2);
 end
elseif strcmp(mode,'stream')
 selected=find(strcmp(designs,'stream'));tl=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');set(f,'Position',[2 2 18.2 16]);
 for panel=1:numel(selected)
  j=selected(panel);ax=nexttile(tl);hold(ax,'on');values=sort(unique([D.Value(strcmp(D.Parameter,ids{j}));defaults(j)]));h=gobjects(0);labels={};
  for k=1:numel(values)
   if abs(values(k)-defaults(j))<1e-12,s=strcmp(D.Parameter,'default');else,s=strcmp(D.Parameter,ids{j})&abs(D.Value-values(k))<1e-12;end
   s=s&strcmp(D.Design,'stream');x=D.Task(s);y=D.(metric)(s);[x,o]=sort(x);y=y(o);
   if isempty(x),continue;end
   if x(1)==1
    if strcmp(metric,'RulesAfter'),initial=D.RulesBefore(s);else,initial=D.MeanUtilityBefore(s);end
    initial=initial(o(1));x=[0;x];y=[initial;y];
   end
   thick=1.1;if abs(values(k)-defaults(j))<1e-12,thick=1.8;end
   if strcmp(metric,'RulesAfter'),hh=stairs(ax,x,y,'Color',colors(k,:),'LineWidth',thick);else,hh=plot(ax,x,y,['-' markers{k}],'Color',colors(k,:),'LineWidth',thick,'MarkerIndices',1:3:numel(x),'MarkerSize',3);end
   h(end+1)=hh;labels{end+1}=sprintf('%.3g (%.2gx)',values(k),values(k)/defaults(j));
  end
  xlabel(ax,'Task index (0 = saved initial state)');ylabel(ax,label);title(ax,meanings{j},'Interpreter','none');xlim(ax,[0 30]);grid(ax,'on');box(ax,'on');legend(ax,h,labels,'FontSize',7,'Location','best','Interpreter','none');
 end
end
set(findall(f,'-property','FontName'),'FontName','Times New Roman');drawnow;[~,name]=fileparts(root);savefig(f,fullfile(root,[name '.fig']));exportgraphics(f,fullfile(root,[name '.png']),'Resolution',600);exportgraphics(f,fullfile(root,[name '.pdf']),'ContentType','vector');
save(fullfile(root,[name '_data.mat']),'D','P','mode','metric','label','-v7');copyfile(fullfile(root,'data','plot_data.csv'),fullfile(root,[name '_data.csv']));
info=struct('figure',name,'axes',numel(findall(f,'Type','axes')),'lines',numel(findall(f,'Type','line')),'stairs',numel(findall(f,'Type','stair')),'patches',numel(findall(f,'Type','patch')),'images',numel(findall(f,'Type','image')),'root',root,'helper',mfilename('fullpath'),'success',true);close(f);
end
