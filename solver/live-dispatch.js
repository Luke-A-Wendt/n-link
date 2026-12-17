// A GPU is selected only after a graphics path has passed a
// constrained numerical smoke test. Ipopt is opt-in, including on failure.
import {solveQP,probeGPU,keepSolversWarm,releaseIdleSolvers} from './solve.js';
import {labels,hardware} from './hardware.js';

// Positive definite, coupled, active upper bound. Unique solution (.75,.50),
// with multiplier .25. An unconstrained solve would give (1,.75).
const check={P:[2,-1,-1,2],q:[-1.25,-.5],lb:[-2,-2],ub:[2,2],A:[[1,1]],l:[-3],u:[1.25]};
const detail=e=>String(e?.message||e).trim().slice(0,265);
const invalid=e=>/invalid number|incorrect (length|row count)|nonempty linear cost|Lower bound exceeds|wrong size|must be (finite|symmetric)|Enter a positive|could not factor|nonfinite iterate/i.test(detail(e));
const cancelled=()=>new DOMException('Solver selection changed','AbortError');

function checkDevice(result,key){
  if(result.backend!==labels[key])throw Error('Unexpected solver returned by worker.');
  if(key==='cpu')return;
  hardware(result);
  if(!result.kernel||!(result.readbacks>0)||!['window','worker'].includes(result.execution))
    throw Error('No GPU iteration readback.');
}

export function liveDispatch(onStatus=()=>{}){
  const release=keepSolversWarm();
  let requested,epoch=0,active,disposed=false,probe=null,running=null;
  function publish(key,note='',probing=false,info={}){
    active={key,requested,probing,adapter:info.adapter||'',kernel:info.kernel,execution:info.execution,note,
      label:key?labels[key]:probing?(requested==='cpu'?'Loading Ipopt':'Checking GPU'):
        requested==='cpu'?'Ipopt unavailable':'GPU unavailable'};
    onStatus(active);return active;
  }
  function cancel(){
    epoch++;probe?.abort(cancelled());running?.abort(cancelled());
    probe=null;running=null;
  }
  async function choose(paths,reason=''){
    const id=epoch,notes=reason?[reason]:[];
    for(const key of paths){
      if(id!==epoch)return;
      publish(null,[...notes,'Testing '+labels[key]+'…'].join(' '),true);
      const ctl=probe=new AbortController(),{signal}=ctl;
      const timer=setTimeout(()=>ctl.abort(new DOMException('Device check timed out','TimeoutError')),key==='cpu'?20000:14000);
      try{
        if(key!=='cpu'){
          const d=await probeGPU({engine:key,signal});
          if(!d.available)throw Error('No compatible device.');
          hardware(d);
        }
        const result=await solveQP(check,{engine:key,signal,tolerance:1e-5,rho:1,maxIterations:128,realtime:true});
        if(id!==epoch)return;
        checkDevice(result,key);
        if(!result.converged||!(Math.abs(result.x?.[0]-.75)<.001&&Math.abs(result.x?.[1]-.5)<.001))
          throw Error('The constrained startup solve missed its known solution.');
        return publish(key,notes.join(' '),false,result);
      }catch(e){
        if(id!==epoch)return;
        notes.push(labels[key]+' unavailable. '+detail(e));
      }finally{clearTimeout(timer);if(probe===ctl)probe=null;}
    }
    if(id===epoch)return publish(null,notes.join(' '));
  }
  function select(key='auto'){
    if(disposed)throw cancelled();
    if(key!=='auto'&&!Object.hasOwn(labels,key))throw RangeError('Unknown live solver.');
    cancel();releaseIdleSolvers();requested=key;
    return choose(key==='auto'?['webgpu','webgl']:[key]);
  }
  async function solve(model,opts={}){
    if(disposed)throw cancelled();
    if(!requested)void select();
    if(!active?.key)throw Error(active?.label||'Solver unavailable');
    const id=epoch,key=active.key;
    opts.signal?.throwIfAborted();
    if(running)throw Error('Previous solve still in flight.');
    const ctl=running=new AbortController();
    // Keep the context and its pipelines hot when a deadline expires. A
    // stale answer is discarded, and there is never a queue of old QPs.
    const timeout=setTimeout(()=>ctl.abort(new DOMException('Local solver stopped responding','TimeoutError')),Math.max(1800,6*(opts.deadlineMs||100)));
    try{
      const result=await solveQP(model,{...opts,engine:key,signal:ctl.signal,realtime:true});
      if(id!==epoch)throw cancelled();
      checkDevice(result,key);
      opts.signal?.throwIfAborted();
      return result;
    }catch(e){
      if(id!==epoch||disposed||invalid(e)||e===opts.signal?.reason)throw e;
      const next=key==='webgpu'&&requested==='auto'?['webgl']:[];
      void choose(next,labels[key]+' failed. '+detail(e));
      throw e;
    }finally{
      clearTimeout(timeout);
      if(running===ctl)running=null;
    }
  }
  solve.available=()=>!!active?.key&&!disposed&&!running;
  solve.isGPU=()=>!!active?.kernel&&!disposed;
  function dispose(){if(!disposed){disposed=true;cancel();release();}}
  return {select,solve,dispose};
}
