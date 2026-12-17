// Compatibility transport for browsers where graphics is exposed on Window
// only. The worker performs model factorization and verifies convergence.
// Native commands execute on the graphics device; WebGL readback yields.
export function graphicsBridge(worker) {
  let closed=false;
  const contexts=new Map(),drivers=new Map();
  async function receive({id,kind,action,argument}) {
    function send(msg,transfer=[]){if(!closed) worker.postMessage({bridgeReply:id,...msg},transfer);}
    try {
      if(action==='open'){
        const ctx=kind==='webgpu'?await (await import('./webgpu.js')).openWebGPU():await (await import('./webgl.js')).openWebGL();
        if(closed){ctx.close();return;}
        contexts.set(kind,ctx);
        send({value:{backend:ctx.backend,adapter:ctx.adapter,software:ctx.software,execution:'window graphics'}});
      } else if(action==='close') {
        drivers.get(kind)?.dispose();drivers.delete(kind);
        contexts.get(kind)?.close();contexts.delete(kind);send({value:true});
      } else if(action==='allocate') {
        const d=await contexts.get(kind).allocate(argument);
        if(closed){d.dispose();return;}
        drivers.set(kind,d);send({value:{kernel:d.kernel}});
      } else if(action==='step') {
        const result=await drivers.get(kind).step(argument);
        // A WebGL reader reuses its CPU staging views between batches.
        const x=result.x.slice(),zu=result.zu.slice();send({value:{x,zu}},[x.buffer,zu.buffer]);
      } else if(action==='dispose'){
        drivers.get(kind)?.dispose();drivers.delete(kind);send({value:true});
      }
    } catch(e) {send({error:e.message||String(e)});}
  }
  function close(){
    closed=true;
    for(const d of drivers.values()) d.dispose();
    for(const ctx of contexts.values()) ctx.close();
    drivers.clear();contexts.clear();
  }
  return {receive,close};
}
