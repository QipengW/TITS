import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
if(!process.argv.includes('--artifact-worker')) {
 await import('./workbook_export_adapter.mjs');
} else {
const {Workbook,SpreadsheetFile}=await import('@oai/artifact-tool');
const root=path.dirname(path.dirname(fileURLToPath(import.meta.url)));
const phase=process.argv[2]??'formal';
if(!['pilot','formal'].includes(phase)) throw Error('Invalid phase');
const mainText=process.argv.includes('--main-text');
const folder=mainText?path.join(root,'Paper_Main_Text','tables'):path.join(root,'tables',phase);
const tables=JSON.parse(await fs.readFile(path.join(folder,'workbook_payload.json'),'utf8'));
const wb=Workbook.create();
const names=mainText?['M01 Maps','M02 Success','M03 Performance']:['T01 Maps','T02 Outcomes','T03 Overall','T04 N1','T05 N2','T06 Response','T07 Internal','T08 Model pairs','T09 Map pairs'];
let i=0,qa=[];
for(const [key,rows] of Object.entries(tables)){
 const sheet=wb.worksheets.add(names[i++]);sheet.showGridLines=false;
 const columns=[...new Set(rows.flatMap(x=>Object.keys(x)))];
 const colCount=Math.max(2,columns.length);
 sheet.getRangeByIndexes(1,1,1,colCount).format.borders={bottom:{style:'thin',color:'#D2DCE3'}};
 sheet.getRange('B2').values=[[key.replaceAll('_',' ')]];
 sheet.getRange('B3').values=[[sheet.name]];
 sheet.getRange('B5').values=[['Actual '+phase+' observations; missing values remain N/A. Statistics are reproducible snapshots, not editable model inputs.']];
 sheet.getRangeByIndexes(0,0,Math.max(8,rows.length+7),colCount+1).format.font={name:'Helvetica Neue',size:10,color:'#233B50'};
 sheet.getRange('B2').format.font={name:'Helvetica Neue',size:14,bold:true,color:'#233B50'};
 const values=rows.map(r=>columns.map(c=>r[c]===null||r[c]===undefined?'N/A':typeof r[c]==='object'?JSON.stringify(r[c]):r[c]));
 if(columns.length){
  sheet.getRangeByIndexes(6,1,1,columns.length).values=[columns];
  const header=sheet.getRangeByIndexes(6,1,1,columns.length);header.format.fill='#F2F2F2';header.format.font.bold=true;header.format.horizontalAlignment='center';header.format.wrapText=true;header.format.rowHeight=42;
  for(let start=0;start<values.length;start+=200) sheet.getRangeByIndexes(start+7,1,Math.min(200,values.length-start),columns.length).values=values.slice(start,start+200);
  const body=sheet.getRangeByIndexes(7,1,Math.max(1,values.length),columns.length);body.format.rowHeight=14;body.format.verticalAlignment='center';body.format.columnWidth=24;
  for(let c=0;c<columns.length;c++){
   const num=rows.some(r=>typeof r[columns[c]]==='number');
   const range=sheet.getRangeByIndexes(7,c+1,Math.max(1,values.length),1);
   range.format.horizontalAlignment=num?'right':'left';
   if(num)range.setNumberFormat(/(^N$|Count|Passed|Executed|Failed|Replicate|_N$)/.test(columns[c])?'0':/(^P$|P_Holm|SensitivityP)/.test(columns[c])?'0.000E+00':/(Clearance|Error|Lateral|Heading)/i.test(columns[c])?'0.000000':'0.0000');
   if(rows.some(r=>typeof r[columns[c]]==='string'&&r[columns[c]].length>40)){range.format.wrapText=true;range.format.autofitRows();}
  }
  sheet.freezePanes.freezeRows(7);sheet.freezePanes.freezeColumns(2);
 }
 sheet.getRange('A1:A8').format.columnWidth=2.83203125;
 qa.push({Sheet:sheet.name,Rows:rows.length,Columns:columns.length});
}
wb.recalculate();
await fs.mkdir(path.join(folder,'previews'),{recursive:true});
for(const q of qa){
 const preview=await wb.render({sheetName:q.Sheet,range:'B2:I14',scale:1.5,format:'png'});
 await fs.writeFile(path.join(folder,'previews',q.Sheet.replaceAll(' ','_')+'.png'),new Uint8Array(await preview.arrayBuffer()));
}
const output=path.join(folder,'Static_Obstacle_Tables.xlsx');await(await SpreadsheetFile.exportXlsx(wb)).save(output);
await fs.writeFile(path.join(folder,'Workbook_Export_QA.json'),JSON.stringify({passed:true,phase,Sheets:qa,Source:'workbook_payload.json',SourceBytes:(await fs.stat(path.join(folder,'workbook_payload.json'))).size},null,2));
console.log(JSON.stringify({Workbook:output,Sheets:qa.length}));
// The bundled renderer owns worker handles; all exports above are awaited.
// End this CLI after durable output rather than keeping its worker loop alive.
process.exit(0);
}
