function plot_parameter_sensitivity()
root=fileparts(mfilename('fullpath'));index=jsondecode(fileread(fullfile(root,'Figure_Index.json')));rows={};
for j=1:numel(index)
 folder=fullfile(root,index(j).Folder);old=path;c=onCleanup(@()path(old));addpath(folder,'-begin');
 result=feval(['plot_' char(index(j).Figure)]);clear c;
 f=openfig(fullfile(folder,[char(index(j).Figure) '.fig']),'invisible');result.openfig=true;result.editableLines=numel(findall(f,'Type','line'));
 editable=[];for type={'stair','line','patch'},objects=findall(f,'Type',type{1});if ~isempty(objects),editable=objects(1);break;end;end
 assert(~isempty(editable),'No native editable data object');before=editable.LineWidth;editable.LineWidth=before+.1;assert(abs(editable.LineWidth-before-.1)<1e-9);editable.LineWidth=before;result.propertyEditVerified=true;
 objects=findall(f,'-property','FontName');result.allFontsTimes=all(strcmpi(get(objects,'FontName'),'Times New Roman'));assert(result.allFontsTimes);close(f);
 temp=tempname;mkdir(temp);copyfile(folder,fullfile(temp,'copied'));copy=fullfile(temp,'copied');
 restoredefaultpath;addpath(copy,'-begin');clear SA_plot;eval(['clear plot_' char(index(j).Figure)]);
 standalone=feval(['plot_' char(index(j).Figure)]);assert(strcmp(standalone.root,copy));assert(startsWith(standalone.helper,copy));result.standalone=true;path(old);clear SA_plot;
 rows{end+1}=result;fprintf('FIGURE_VERIFIED %s\n',index(j).Figure); %#ok<AGROW>
end
fid=fopen(fullfile(root,'audit','matlab_figure_QA.json'),'w');fprintf(fid,'%s',jsonencode(rows));fclose(fid);
end
