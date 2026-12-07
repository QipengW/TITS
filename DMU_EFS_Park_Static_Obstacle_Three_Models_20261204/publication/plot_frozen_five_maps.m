function plot_frozen_five_maps
% Standalone input-map figure; no planner, performance sample or retuning.
root=fileparts(mfilename('fullpath'));maps=jsondecode(fileread(fullfile(root,'frozen_maps.json')));
if isstruct(maps),maps=num2cell(maps);end
names=["S0","S1","S2","N1","N2"];colors=[.18,.18,.18;.7,.3,.06;1,.78,.42];
set(groot,'defaultAxesFontName','Times New Roman','defaultTextFontName','Times New Roman','defaultAxesFontSize',8);
fig=figure('Visible','off','Color','w','Units','inches','Position',[.5,.5,7.16,4.0]);tiledlayout(2,3,'TileSpacing','compact','Padding','loose');
for i=1:5
 ax=nexttile;hold(ax,'on');j=find(cellfun(@(z)string(z.Map)==names(i)&&z.Width_m==5.5,maps),1);assert(~isempty(j));m=maps{j};
 for a=m.OriginalBoundary',plot(ax,a([1,3]),a([2,4]),'-','Color',colors(1,:),'LineWidth',.8);end
 for a=m.HistoricalAdded',plot(ax,a([1,3]),a([2,4]),'-','Color',colors(2,:),'LineWidth',1.5);end
 for b=m.NewRectangles',patch(ax,b([1,3,3,1]),b([2,2,4,4]),colors(3,:),'EdgeColor',colors(2,:));end
 drawbody(ax,m.qStart,[.32,.38,.42],'-');drawbody(ax,m.qGoal,[.18,.32,.56],'--');
 axis(ax,'equal');xlim(ax,[-12.8,12.8]);ylim(ax,[-6.5,6.2]);xlabel(ax,'x (m)');ylabel(ax,'y (m)');title(ax,sprintf('(%c) %s',96+i,names(i)));box(ax,'on');
end
ax=nexttile;axis(ax,'off');text(ax,0,.9,{'W = 5.5 m; slot = 2.5 x 6.0 m';'Black: original boundaries';'Brown: historical obstacle segments';'Orange: new solid rectangles';'Solid vehicle: nominal initial pose';'Dashed vehicle: target pose'},'Units','normalized','FontSize',8,'VerticalAlignment','top');
savefig(fig,fullfile(root,'Frozen_Five_Maps.fig'));exportgraphics(fig,fullfile(root,'Frozen_Five_Maps.pdf'),'ContentType','vector');exportgraphics(fig,fullfile(root,'Frozen_Five_Maps.png'),'Resolution',600);close(fig);
check=openfig(fullfile(root,'Frozen_Five_Maps.fig'),'invisible');assert(numel(findall(check,'Type','axes'))==6&&isempty(findall(check,'Type','image')));close(check);
fid=fopen(fullfile(root,'MATLAB_Geometry_QA.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(struct('Passed',true,'EditableFIGReopened',true,'Maps',5,'RepresentativeWidth_m',5.5,'PlannerCalls',0)));fclose(fid);
end
function drawbody(ax,q,color,style)
q=q(:)';v=[3.44,.958;3.44,-.958;-1.015,-.958;-1.015,.958;3.44,.958];a=q(3);v=v*[cos(a),sin(a);-sin(a),cos(a)]+q(1:2);plot(ax,v(:,1),v(:,2),style,'Color',color,'LineWidth',.8);plot(ax,q(1),q(2),'.','Color',color);
end
