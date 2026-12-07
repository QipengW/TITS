import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {createRequire} from 'node:module';
const root=path.dirname(fileURLToPath(import.meta.url));
let api;try{api=await import('@oai/artifact-tool');}catch(e){
 const runtime=process.env.CODEX_ARTIFACT_RUNTIME||'C:/Users/15702/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules';
 const require=createRequire(path.join(runtime,'package.json'));api=await import(pathToFileURL(require.resolve('@oai/artifact-tool')).href);
}
const {Workbook,SpreadsheetFile}=api.Workbook?api:api.default;if(!Workbook||!SpreadsheetFile)throw new Error('Required artifact-tool public workbook exports unavailable');
const input=JSON.parse(await fs.readFile(path.join(root,'statistics/workbook_input.json'),'utf8'));
const wb=Workbook.create();
const settings=input.settings.map(p=>({...p,values:p.values.join(', ')}));
const columns=['Parameter','Value','IsDefault','Actual_N','FullPassed','FullFailed','PlanningTime_s_Mean','PlanningTime_s_SD','Length_m_Mean','Length_m_SD','WorstCertifiedClearance_m','RMSLateral_m_Mean','RMSLateral_m_SD','Length_m_N','Duration_s_N','RMSLateral_m_N','SafetyViolationRuns','ConstraintViolationRuns'];
const narrow=rows=>rows.map(r=>Object.fromEntries(columns.map(c=>[c,r[c]])));
const streamColumns=[...columns,'RulesAfter_Mean','RulesAfter_SD','RulesAfter_Max','EFSCreateTotal','EFSMergeTotal','EFSPruneTotal','MeanUtilityAfter_Mean'];
const tables=[['Sensitivity summary',input.summary],['OAT results',narrow(input.compact.filter(r=>r.Design==='oat'&&r.Width_m==='all'))],['EFS stream results',input.stream.map(r=>Object.fromEntries(streamColumns.map(c=>[c,r[c]])))],['Settings',settings],['Stage outcomes',input.outcomes],['All trials',input.trials]];
for(const [name,rows] of tables){
 if(!rows.length)continue;
 const sh=wb.worksheets.add(name);sh.showGridLines=false;const cols=Object.keys(rows[0]);
 const matrix=[cols,...rows.map(r=>cols.map(c=>r[c]??null))];const all=sh.getRangeByIndexes(0,0,matrix.length,cols.length);all.values=matrix;
 all.format.font={name:'Times New Roman',size:10};all.format.rowHeight=20;all.format.columnWidth=18;
 const head=sh.getRangeByIndexes(0,0,1,cols.length);head.format.fill='#273F50';head.format.font={name:'Times New Roman',size:10,bold:true,color:'#FFFFFF'};head.format.wrapText=true;head.format.rowHeight=48;
 for(let j=0;j<cols.length;j++){
  const c=cols[j];const r=sh.getRangeByIndexes(1,j,rows.length,1);
  if(typeof rows.find(x=>x[c]!==null&&x[c]!==undefined)?.[c]==='number')r.setNumberFormat(!/(_Mean|_SD|Change)/.test(c)&&/(_N$|Passed|Failed|Runs|Seed|Task|Rules|Created|Merged|Pruned|Total)/.test(c)?'0':'0.0000');
  if(/RMS|Lateral|Lower|Clearance|Position|Heading|MaxRate/.test(c)&&!/(_N$|Runs)/.test(c))r.setNumberFormat('0.000000');
  if(/RawExcess/.test(c))r.setNumberFormat('0.000E+00');
  if(['Description','mechanism','calls','Source','Reason','Classification','ClassificationRule','PilotFailureReason','ReplanFailureReason'].includes(c)){const region=sh.getRangeByIndexes(0,j,matrix.length,1);region.format.columnWidth=65;region.format.wrapText=true;}
  if(['Parameter','meaning','variable','RunID'].includes(c))sh.getRangeByIndexes(0,j,matrix.length,1).format.columnWidth=28;
 }
 all.format.autofitRows();head.format.rowHeight=48;
 sh.freezePanes.freezeRows(1);sh.freezePanes.freezeColumns(3);
}
wb.recalculate();
await fs.writeFile(path.join(root,'audit/workbook_inspection.json'),JSON.stringify(await wb.inspect({kind:'match',searchTerm:'#REF!|#DIV/0!|#VALUE!|#NAME\\?',options:{useRegex:true,maxResults:20},maxChars:3000})));
const preview=await wb.render({sheetName:'OAT results',range:'A1:H10',scale:1.5,format:'png'});await fs.writeFile(path.join(root,'audit/workbook_preview.png'),new Uint8Array(await preview.arrayBuffer()));
const output=await SpreadsheetFile.exportXlsx(wb);await output.save(path.join(root,'Parameter_Sensitivity_Summary.xlsx'));console.log('SENSITIVITY_WORKBOOK_EXPORTED');
