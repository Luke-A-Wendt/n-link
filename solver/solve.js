import {graphicsBridge} from './window-graphics.js';

/**
 * One worker handles each active solve. Sequential subproblems reuse an idle
 * runtime and graphics context. Idle sessions expire, releasing WASM heaps.
 */
const idle=new Map();
let holds=0;
function expire(client){
  clearTimeout(client.expiry);
  if(!holds)client.expiry=setTimeout(()=>close(client),12000);
}
// Keep both initialized engines available during alternating trials.
export function keepSolversWarm(){
  holds++;
  for(const client of idle.values())clearTimeout(client.expiry);
  let released=false;
  return ()=>{if(released)return;released=true;holds--;if(!holds)for(const client of idle.values())expire(client);};
}
function close(client) {
  clearTimeout(client.expiry);
  if(idle.get(client.engine)===client) idle.delete(client.engine);
  client.worker.terminate();client.bridge.close();
}
function acquire(engine) {
  const available=idle.get(engine);
  if(available){clearTimeout(available.expiry);idle.delete(engine);return available;}
  const worker=new Worker(new URL('./worker.js',import.meta.url),{type:'module'});
  return {worker,engine,bridge:graphicsBridge(worker)};
}
function release(client) {
  const previous=idle.get(client.engine);
  if(previous) close(previous);
  client.worker.onmessage=null;
  client.worker.onerror=()=>close(client);
  client.worker.onmessageerror=()=>close(client);
  expire(client);
  idle.set(client.engine,client);
}
export function releaseIdleSolvers() {for(const client of [...idle.values()]) close(client);}
if(typeof addEventListener==='function') addEventListener('pagehide',releaseIdleSolvers);
function request(message,{signal,onProgress}={}) {
  if(signal?.aborted) return Promise.reject(signal.reason||new DOMException('Run stopped','AbortError'));
  if(location.protocol==='file:') return Promise.reject(Error('Serve this folder on localhost or open it on GitHub Pages to run browser workers.'));
  return new Promise((resolve,reject)=>{
    const client=acquire(message.engine),{worker,bridge}=client;
    let timer,finished=false;
    const stop=(ok,value)=>{
      if(finished) return;finished=true;
      clearTimeout(timer);signal?.removeEventListener('abort',abort);
      if(ok){release(client);resolve(value);}else{close(client);reject(value);}
    };
    const abort=()=>stop(false,signal.reason||new DOMException('Run stopped','AbortError'));
    const arm=()=>{clearTimeout(timer);timer=setTimeout(()=>stop(false,Error('Local solver timed out. Try a smaller example or a different graphics backend.')),message.type==='probe'?16000:120000);};
    signal?.addEventListener('abort',abort,{once:true});
    worker.onmessage=({data})=>{
      if(data.bridge){arm();void bridge.receive(data.bridge);return;}
      if(data.progress){arm();onProgress?.(data.progress);return;}
      data.error?stop(false,Error(data.error)):stop(true,data.result);
    };
    worker.onerror=e=>stop(false,Error(e.message||'The local solver worker could not start.'));
    worker.onmessageerror=()=>stop(false,Error('Could not read the worker’s result.'));
    arm();
    try{worker.postMessage(message);}catch(e){stop(false,e);}
  });
}
export function probeGPU({engine='gpu',signal,onProgress}={}) {
  if(!['gpu','webgpu','webgl'].includes(engine)) return Promise.reject(Error('Choose a supported graphics backend.'));
  return request({engine,type:'probe'},{signal,onProgress});
}
export function solveQP(model,{engine='gpu',tolerance=1e-4,maxIterations=3000,rho=1,realtime=false,signal,onProgress}={}) {
  if(!['gpu','cpu','webgpu','webgl'].includes(engine)) return Promise.reject(Error('Choose a supported solver engine.'));
  if(!(Number.isFinite(tolerance)&&tolerance>0&&Number.isSafeInteger(maxIterations)&&maxIterations>0&&Number.isFinite(rho)&&rho>0)){
    return Promise.reject(Error('Enter a positive tolerance, penalty and iteration count.'));
  }
  return request({type:'solve',engine,model,options:{tolerance,maxIterations,rho,realtime}},{signal,onProgress});
}

// A batch contains independent, identically shaped QPs. There is no dense
// block-diagonal allocation. Every per-instance result has its own diagnostics.
export function solveBatch(models,{engine='gpu',tolerance=1e-4,maxIterations=4000,rho=1,signal,onProgress}={}) {
  if(!models.length || models.length>512)throw Error('An invalid number of instances was requested.');
  if(!['cpu','gpu','webgpu','webgl'].includes(engine))throw Error('Unknown engine.');
  return request({type:'batch',engine,models,options:{tolerance,maxIterations,rho}},{signal,onProgress});
}
