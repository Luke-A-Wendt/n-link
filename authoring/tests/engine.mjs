// Node-only loader for the same CasADi modules and Ipopt side module served
// to the browser. No browser, network, installed package or graphics mock.
import {createRequire} from 'node:module';
import {readFile} from 'node:fs/promises';
import {compileFunction} from 'node:vm';
import {fileURLToPath} from 'node:url';
import {dirname,join} from 'node:path';
import {ipopt} from '../../solver/ipopt.js';
import {normalize,measure} from '../../solver/model.js';

let initialized;
async function initialize(){
  const src=new URL('../../solver/ipopt-runtime/casadi.js',import.meta.url);
  const filename=fileURLToPath(src),require=createRequire(src);
  const module={exports:{}};
  // Override just the generated wrapper's filename resolver in memory.
  // This avoids temporary file copies and leaks if a worker is terminated.
  const load=compileFunction(await readFile(src,'utf8'),['module','require','__dirname'],{filename});
  const paths={join:(dir,name)=>join(dir,name==='libcasadi_nlpsol_ipopt.so'?'ipopt.wasm':name)};
  const wasm=require('./casadi_wasm.js');
  let warned=false;
  function printErr(...args){
    // Emscripten emits this unsupported accounting call repeatedly. Keep
    // the first warning and leave all other diagnostics intact.
    if(args[0]==='warning: unsupported syscall: __syscall_getrusage'){
      if(warned)return;
      warned=true;
    }
    console.error(...args);
  }
  function resolve(id){
    if(id==='path')return paths;
    if(id==='./casadi_wasm.js')return options=>wasm({...options,printErr});
    return require(id);
  }
  load(module,resolve,dirname(filename));
  const ca=await module.exports();
  await ca.load_nlpsol('ipopt');
  return ca;
}
export function getIpopt(){return initialized??=initialize();}

export async function solve(qp,options){
  if(options.engine!=='cpu')throw Error('The Node Ipopt harness requires explicit CPU selection.');
  const start=performance.now(),model=normalize(qp);
  const result=await ipopt(model,options,getIpopt);
  Object.assign(result,measure(model,result.x,result.lamBound,result.lamRow));
  delete result.lamBound;delete result.lamRow;
  result.elapsedMs=performance.now()-start;
  return result;
}

// Install the site worker and route only Ipopt messages through the Node
// loader above. Keep the browser worker's message shape and transfers.
export async function installNodeWorker(url=new URL('../../solver/worker.js',import.meta.url)){
  await import(url);
  const dispatch=self.onmessage;
  self.onmessage=async event=>{
    const {type,engine,model,options}=event.data;
    if(type!=='solve'||engine!=='cpu')return dispatch(event);
    try{
      self.postMessage({progress:{phase:'loading',backend:'Ipopt WASM'}});
      const result=await solve(model,{...options,engine});
      self.postMessage({result},[result.x.buffer]);
    }catch(e){self.postMessage({error:e.message??String(e)});}
  };
}
