import {software} from './hardware.js';

// One workgroup per small QP. The full live grid (up to 48 decisions and
// 576 split rows) fits in 5.25 KiB of shared memory per workgroup. No thread
// can leave early, since both barriers must be reached by the whole group.
const MAX_PRIMAL=64,MAX_ROWS=640,THREADS=128;
const dimensions='struct Dimensions { n:u32, h:u32, lanes:u32, rounds:u32 }';
const fusedSource=`
${dimensions}
@group(0) @binding(0) var<storage,read> affine:array<f32>;
@group(0) @binding(1) var<storage,read> constraints:array<f32>;
@group(0) @binding(2) var<storage,read> bias:array<f32>;
@group(0) @binding(3) var<storage,read> bounds:array<f32>;
@group(0) @binding(4) var<storage,read_write> primal:array<f32>;
@group(0) @binding(5) var<storage,read_write> split:array<f32>;
@group(0) @binding(6) var<uniform> dims:Dimensions;
var<workgroup> localX:array<f32,${MAX_PRIMAL}>;
var<workgroup> localZU:array<vec2<f32>,${MAX_ROWS}>;

@compute @workgroup_size(${THREADS})
fn iterate(@builtin(workgroup_id) groupId:vec3<u32>, @builtin(local_invocation_index) tid:u32) {
  let x0=groupId.x*dims.n;
  let row0=groupId.x*dims.h;
  for (var r=tid;r<dims.h;r+=${THREADS}u) {
    let k=4u*(row0+r);
    localZU[r]=vec2<f32>(split[k],split[k+1u]);
  }
  workgroupBarrier();
  for (var it=0u;it<dims.rounds;it+=1u) {
    if(tid<dims.n) {
      let i=x0+tid;
      var v=bias[i];
      for(var j=0u;j<dims.h;j+=1u) {
        v+=affine[i*dims.h+j]*(localZU[j].x-localZU[j].y);
      }
      localX[tid]=v;
    }
    workgroupBarrier();
    for (var r=tid;r<dims.h;r+=${THREADS}u) {
      let i=row0+r;
      var ax=0.0;
      for(var j=0u;j<dims.n;j+=1u) {ax+=constraints[i*dims.n+j]*localX[j];}
      let old=localZU[r];
      let relaxed=1.6*ax-0.6*old.x;
      let z=clamp(relaxed+old.y,bounds[4u*i],bounds[4u*i+1u]);
      localZU[r]=vec2<f32>(z,old.y+relaxed-z);
    }
    workgroupBarrier();
  }
  if(tid<dims.n) {primal[x0+tid]=localX[tid];}
  for (var r=tid;r<dims.h;r+=${THREADS}u) {
    let k=4u*(row0+r);
    split[k]=localZU[r].x;
    split[k+1u]=localZU[r].y;
  }
}`;

// A larger QP needs more than one workgroup. Each dispatch is a separate
// WebGPU usage scope. Keep the pairs in one compute pass and read back once.
const source=`
${dimensions}
@group(0) @binding(0) var<storage,read> coeff:array<f32>;
@group(0) @binding(1) var<storage,read> extra:array<f32>;
@group(0) @binding(2) var<storage,read> src:array<f32>;
@group(0) @binding(3) var<storage,read_write> dst:array<f32>;
@group(0) @binding(4) var<uniform> dims:Dimensions;

@compute @workgroup_size(64)
fn xStep(@builtin(global_invocation_id) id:vec3<u32>) {
  let i=id.x;if (i>=dims.n*dims.lanes) {return;}
  let offset=4u*(i/dims.n)*dims.h;
  var v=extra[i];
  for(var j=0u;j<dims.h;j+=1u) {v+=coeff[i*dims.h+j]*(src[offset+4u*j]-src[offset+4u*j+1u]);}
  dst[i]=v;
}
@compute @workgroup_size(64)
fn zStep(@builtin(global_invocation_id) id:vec3<u32>) {
  let i=id.x;if(i>=dims.h*dims.lanes) {return;}
  let offset=(i/dims.h)*dims.n;
  var ax=0.0;
  for(var j=0u;j<dims.n;j+=1u) {ax+=coeff[i*dims.n+j]*src[offset+j];}
  let k=4u*i;let old=dst[k];let u=dst[k+1u];
  let relaxed=1.6*ax-0.6*old;
  let z=clamp(relaxed+u,extra[k],extra[k+1u]);dst[k]=z;dst[k+1u]=u+relaxed-z;
}`;

async function selectDevice(gpu) {
  let reason='WebGPU returned no adapter.';
  for(const preference of [{powerPreference:'high-performance'},undefined]){
    let adapter;
    try {adapter=await gpu.requestAdapter(preference);}
    catch(e){reason=e.message||reason;continue;}
    if(!adapter)continue;
    let info=adapter.info;
    if(!info&&adapter.requestAdapterInfo)try{info=await adapter.requestAdapterInfo();}catch{}
    const description=info?.description;
    const signature=[description,info?.vendor,info?.architecture,info?.device].filter(Boolean).join(' ');
    const name=description||signature||'WebGPU adapter';
    if(software({adapter:signature,isFallbackAdapter:info?.isFallbackAdapter||adapter.isFallbackAdapter})){
      reason='WebGPU reported a fallback or software adapter ('+name+').';
      continue;
    }
    try {return {device:await adapter.requestDevice(),name};}
    catch(e){reason=e.message||reason;}
  }
  throw Error(reason);
}

export async function openWebGPU() {
  if(!globalThis.navigator?.gpu)throw Error('WebGPU is unavailable in this browser context.');
  const {device,name}=await selectDevice(navigator.gpu);
  const idle=[];
  let lost,closed=false;
  const close=()=>{
    if(closed)return;
    closed=true;
    for(const block of idle.splice(0))block.destroy();
    device.destroy();
  };
  device.lost.then(e=>{lost=e.message||'Device lost';});
  // A failed submission must never expose a previous window's readback.
  device.addEventListener?.('uncapturederror',e=>{lost=e.error?.message||'Graphics command failed';});
  const check=()=>{
    if(lost||closed)throw Error('WebGPU device lost: '+(lost||'context closed'));
  };
  try {
    const make=(module,entryPoint)=>device.createComputePipelineAsync({
      label:'ADMM '+entryPoint,layout:'auto',compute:{module,entryPoint}});
    const module=device.createShaderModule({code:source,label:'ADMM paired updates'});
    const [xp,zp]=await Promise.all([make(module,'xStep'),make(module,'zStep')]);
    const lim=device.limits;
    let fused;
    // Constrained implementations may only provide four storage bindings.
    // Keep the paired GPU updates available there and on older WGSL drivers.
    if(lim.maxStorageBuffersPerShaderStage>=6&&lim.maxComputeInvocationsPerWorkgroup>=THREADS&&
        lim.maxComputeWorkgroupSizeX>=THREADS&&lim.maxComputeWorkgroupStorageSize>=MAX_ROWS*8+MAX_PRIMAL*4){
      device.pushErrorScope('validation');
      try {
        const fast=device.createShaderModule({code:fusedSource,label:'ADMM shared-memory iteration'});
        fused=await make(fast,'iterate');
      }catch{fused=null;}
      finally{if(await device.popErrorScope())fused=null;}
    }
    check();
    const U=GPUBufferUsage,store=U.STORAGE|U.COPY_DST;
    const group=(pipeline,entries)=>device.createBindGroup({layout:pipeline.getBindGroupLayout(0),
      entries:entries.map((buffer,binding)=>({binding,resource:{buffer}}))});
    async function create(n,h,lanes,key) {
      const nx=n*lanes,rows=h*lanes;
      const batch=fused&&n<=MAX_PRIMAL&&h<=MAX_ROWS&&lanes<=lim.maxComputeWorkgroupsPerDimension;
      const bytes=n*rows*4;
      if((!batch&&Math.max(nx,rows)>64*lim.maxComputeWorkgroupsPerDimension)||
          Math.max(bytes,rows*16,nx*4)>lim.maxStorageBufferBindingSize||
          Math.max(bytes,(nx+4*rows)*4)>lim.maxBufferSize)throw Error('Example exceeds this WebGPU adapter’s buffer or dispatch limit.');
      const buffers=[];
      const buffer=(label,size,usage=store)=>{
        const b=device.createBuffer({label,size,usage});buffers.push(b);return b;
      };
      const destroy=()=>buffers.forEach(b=>b.destroy());
      device.pushErrorScope('validation');device.pushErrorScope('out-of-memory');
      try {
        const b=buffer('ADMM affine map',bytes),d=buffer('ADMM constraints',bytes);
        const offset=buffer('ADMM affine offset',nx*4),limits=buffer('ADMM box',rows*16);
        const output=buffer('Primal iterate',nx*4,U.STORAGE|U.COPY_SRC);
        const zu=buffer('Split and dual iterate',rows*16,store|U.COPY_SRC);
        const dims=buffer('Dimensions',16,U.UNIFORM|U.COPY_DST);
        const read=buffer('Batch readback',(nx+4*rows)*4,U.MAP_READ|U.COPY_DST);
        const block={key,b,d,offset,limits,output,zu,dims,read,destroy,
          size:buffers.reduce((v,b)=>v+b.size,0)};
        if(batch)block.fGroup=group(fused,[b,d,offset,limits,output,zu,dims]);
        else {
          block.xGroup=group(xp,[b,offset,zu,output,dims]);
          block.zGroup=group(zp,[d,limits,output,zu,dims]);
        }
        return block;
      }catch(e){destroy();throw e;}
      finally{
        const errors=await Promise.all([device.popErrorScope(),device.popErrorScope()]);
        const error=errors.find(Boolean);
        if(error){destroy();throw Error(error.message);}
      }
    }
    // Cache only small, idle blocks. Every lease uploads the new coefficients
    // and starting iterate. No solution state leaks across MPC windows.
    async function allocate({n,h,D,B,base,bounds,state,lanes=1}) {
      check();
      const key=n+'x'+h+'x'+lanes;
      const index=idle.findIndex(block=>block.key===key);
      const block=index<0?await create(n,h,lanes,key):idle.splice(index,1)[0];
      const {output,zu,dims,read,xGroup,zGroup,fGroup}=block;
      const nx=n*lanes,rows=h*lanes;
      const sizes=Uint32Array.of(n,h,lanes,0);
      let disposed=false,busy=false,failed=false;
      try{
        check();
        const upload=(buffer,data)=>{
          if(buffer.size!==data.byteLength)throw Error('Wrong size for WebGPU '+buffer.label);
          device.queue.writeBuffer(buffer,0,data);
        };
        upload(block.b,B);upload(block.d,D);upload(block.offset,base);upload(block.limits,bounds);upload(zu,state);
        if(!fGroup)device.queue.writeBuffer(dims,0,sizes);
      }catch(e){block.destroy();throw e;}
      const dispose=()=>{
        if(disposed)return;
        disposed=true;
        if(closed||lost||busy||failed||block.size>4*1024*1024){block.destroy();return;}
        if(idle.length>=4)idle.shift().destroy();
        idle.push(block);
      };
      async function step(count){
        if(disposed||failed||busy)throw Error('WebGPU solve is inactive or already running.');
        if(!Number.isSafeInteger(count)||count<1||count>0xffffffff)throw Error('Invalid ADMM iteration count.');
        check();busy=true;
        try{
          const cmd=device.createCommandEncoder();
          const pass=cmd.beginComputePass();
          if(fGroup){
            sizes[3]=count;
            device.queue.writeBuffer(dims,0,sizes);
            pass.setPipeline(fused);pass.setBindGroup(0,fGroup);pass.dispatchWorkgroups(lanes);
          }else{
            for(let k=0;k<count;k++){
              pass.setPipeline(xp);pass.setBindGroup(0,xGroup);pass.dispatchWorkgroups(Math.ceil(nx/64));
              pass.setPipeline(zp);pass.setBindGroup(0,zGroup);pass.dispatchWorkgroups(Math.ceil(rows/64));
            }
          }
          pass.end();
          cmd.copyBufferToBuffer(output,0,read,0,nx*4);
          cmd.copyBufferToBuffer(zu,0,read,nx*4,rows*16);
          device.queue.submit([cmd.finish()]);
          await read.mapAsync(GPUMapMode.READ);
          try {
            check();
            const v=new Float32Array(read.getMappedRange());
            return {x:v.slice(0,nx),zu:v.slice(nx)};
          }finally{read.unmap();}
        }catch(e){failed=true;throw e;}
        finally{busy=false;}
      }
      return {dispose,step,kernel:fGroup?'Fused compute':'Paired compute'};
    }
    return {backend:'WebGPU ADMM',adapter:name,software:false,close,allocate};
  }catch(e){close();throw e;}
}
