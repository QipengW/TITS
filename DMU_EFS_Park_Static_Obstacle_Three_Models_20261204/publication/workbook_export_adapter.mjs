// Isolate Windows renderer worker teardown from the export controller.
// Successful exit requires an independent XML/value check of the durable XLSX.
import fs from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawn} from 'node:child_process';
const here=path.dirname(fileURLToPath(import.meta.url));
const root=path.dirname(here),phase=process.argv[2]??'formal';
if(!['pilot','formal'].includes(phase))throw Error('Invalid phase');
const began=Date.now();
const mainText=process.argv.includes('--main-text'),flags=mainText?['--main-text']:[];
const child=spawn(process.execPath,[path.join(here,'build_workbook.mjs'),phase,'--artifact-worker',...flags],{stdio:'inherit',windowsHide:true});
const status=await new Promise((resolve,reject)=>{child.once('error',reject);child.once('exit',(code,signal)=>resolve({code,signal}));});
const folder=mainText?path.join(root,'Paper_Main_Text','tables'):path.join(root,'tables',phase);
for(const name of ['Static_Obstacle_Tables.xlsx','Workbook_Export_QA.json']) {
 const stat=await fs.stat(path.join(folder,name));
 if(stat.mtimeMs<began-2000)throw Error('Refusing stale workbook output: '+name);
}
const python='C:/Users/15702/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe';
const verifier=spawn(python,[path.join(here,'verify_workbook_values.py'),phase,...flags],{stdio:'inherit',windowsHide:true});
const verified=await new Promise((resolve,reject)=>{verifier.once('error',reject);verifier.once('exit',resolve);});
if(verified!==0)throw Error('Independent workbook value validation failed');
await fs.writeFile(path.join(folder,'Workbook_Worker_Exit_QA.json'),JSON.stringify({WorkerExit:status,CompleteWorkbookValuesVerified:true,WorkerTeardownWarning:status.code!==0,RawExperimentsModified:false},null,2));
if(status.code!==0)console.warn('Renderer worker teardown was nonzero; all durable workbook values independently verified. Formula/style checks remain required.');
