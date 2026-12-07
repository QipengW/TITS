import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {Workbook,SpreadsheetFile} from '@oai/artifact-tool';
const root=path.dirname(fileURLToPath(import.meta.url));
const input=JSON.parse(await fs.readFile(path.join(root,'audit/workbook_input.json'),'utf8'));
const wb=Workbook.create();
const categories=['Planning efficiency','Path quality','Safety','Trajectory execution','Tracking'];
const tables=[['Complete outcomes',input.outcomes],...categories.map(c=>[c,input.summary.filter(r=>r.Category===c)])];
for(const [name,rows] of tables){
 const sheet=wb.worksheets.add(name);sheet.showGridLines=false;
 const cols=Object.keys(rows[0]);
 const values=[cols,...rows.map(r=>cols.map(c=>Number.isNaN(r[c])?null:r[c]))];
 const range=sheet.getRangeByIndexes(0,0,values.length,cols.length);range.values=values;
 range.format.font={name:'Times New Roman',size:10};range.format.rowHeight=20;range.format.columnWidth=17;
 const header=sheet.getRangeByIndexes(0,0,1,cols.length);header.format.fill='#273F50';header.format.font={name:'Times New Roman',size:10,bold:true,color:'#FFFFFF'};header.format.wrapText=true;header.format.rowHeight=36;
 sheet.getRangeByIndexes(1,0,rows.length,cols.length).setNumberFormat('0.0000');
 for(const col of ['Actual_N','Eligible_N','Valid_N','MissingEligible_N','FullPassed','FullFailed','N']){const j=cols.indexOf(col);if(j>=0)sheet.getRangeByIndexes(1,j,rows.length,1).setNumberFormat('0');}
 for(const col of ['Metric','Label','Population','Model']){const j=cols.indexOf(col);if(j>=0)sheet.getRangeByIndexes(0,j,values.length,1).format.columnWidth=col==='Metric'?40:col==='Label'?36:24;}
 sheet.freezePanes.freezeRows(1);
}
wb.recalculate();
await fs.writeFile(path.join(root,'audit/workbook_inspection.json'),JSON.stringify(await wb.inspect({kind:'match',searchTerm:'#REF!|#DIV/0!|#VALUE!|#NAME\\?',options:{useRegex:true,maxResults:20},maxChars:2000})));
const preview=await wb.render({sheetName:'Complete outcomes',range:'A1:G12',scale:1.5,format:'png'});await fs.writeFile(path.join(root,'audit/workbook_preview.png'),new Uint8Array(await preview.arrayBuffer()));
const xlsx=await SpreadsheetFile.exportXlsx(wb);await xlsx.save(path.join(root,'Comparison_Results_Summary.xlsx'));
console.log('SUMMARY_WORKBOOK_EXPORTED');
