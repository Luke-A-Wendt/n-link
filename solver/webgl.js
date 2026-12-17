// Core WebGL 2 transform feedback writes shader output into a buffer. A
// pixel-unpack transfer makes it sampleable by the next vertex dispatch.
// Floating-point render targets and GL extensions are unnecessary here.
const common=`#version 300 es
precision highp float;
precision highp int;
precision highp sampler2D;
uniform sampler2D coeff;
uniform sampler2D extra;
uniform sampler2D inp;
uniform sampler2D prevState;
uniform int width;
uniform int stride;
`;
const xShader=common+`out float result;
void main(){
  int i=gl_VertexID;int lane=i/stride;
  float v=texelFetch(extra,ivec2(i%stride,lane),0).x;
  for(int j=0;j<width;j++){
    vec2 zu=texelFetch(inp,ivec2(j,lane),0).xy;
    v+=texelFetch(coeff,ivec2(j,i),0).x*(zu.x-zu.y);
  }
  result=v;gl_Position=vec4(0,0,0,1);gl_PointSize=1.;
}`;
const zShader=common+`out vec4 result;
void main(){
  int i=gl_VertexID;int lane=i/stride;float ax=0.;
  for(int j=0;j<width;j++) ax+=texelFetch(coeff,ivec2(j,i),0).x*texelFetch(inp,ivec2(j,lane),0).x;
  vec2 old=texelFetch(prevState,ivec2(i%stride,lane),0).xy;
  vec2 limits=texelFetch(extra,ivec2(i%stride,lane),0).xy;
  float relaxed=1.6*ax-0.6*old.x;float z=clamp(relaxed+old.y,limits.x,limits.y);
  result=vec4(z,old.y+relaxed-z,0.,0.);gl_Position=vec4(0,0,0,1);gl_PointSize=1.;
}`;
const fragment=`#version 300 es
precision highp float;
out vec4 color;
void main(){color=vec4(0.);}
`;
function compile(gl,code,units) {
  const program=gl.createProgram(),shaders=[];
  try {
    for(const [kind,src] of [[gl.VERTEX_SHADER,code],[gl.FRAGMENT_SHADER,fragment]]) {
      const shader=gl.createShader(kind);shaders.push(shader);gl.shaderSource(shader,src);gl.compileShader(shader);
      if(!gl.getShaderParameter(shader,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(shader));
      gl.attachShader(program,shader);
    }
    gl.transformFeedbackVaryings(program,['result'],gl.INTERLEAVED_ATTRIBS);gl.linkProgram(program);
    if(!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    ['coeff','extra','inp','prevState'].forEach((name,i)=>{
      const loc=gl.getUniformLocation(program,name);if(loc!=null) gl.uniform1i(loc,units[i]);
    });
    return {program,stride:gl.getUniformLocation(program,'stride'),width:gl.getUniformLocation(program,'width')};
  } catch(e) {gl.deleteProgram(program);throw e;}
  finally {shaders.forEach(s=>gl.deleteShader(s));}
}
export async function openWebGL() {
  const canvas=globalThis.document?.createElement('canvas') ?? (typeof OffscreenCanvas==='function'?new OffscreenCanvas(1,1):null);
  if(!canvas) throw Error('This browser does not expose an offscreen WebGL canvas.');
  // Prefer a high-performance adapter without opting into software rendering.
  // A browser may mask the name even on a hardware context.
  const options={antialias:false,alpha:false,depth:false,stencil:false,failIfMajorPerformanceCaveat:true};
  const gl=canvas.getContext('webgl2',{...options,powerPreference:'high-performance'})||
           canvas.getContext('webgl2',options);
  if(!gl) throw Error('WebGL 2 did not provide a graphics context with hardware acceleration requested.');
  const ext=gl.getExtension('WEBGL_debug_renderer_info');
  const adapter=(ext && gl.getParameter(ext.UNMASKED_RENDERER_WEBGL))||gl.getParameter(gl.RENDERER)||'WebGL 2 renderer';
  const lose=()=>gl.getExtension('WEBGL_lose_context')?.loseContext();
  if(/swiftshader|llvmpipe|softpipe|lavapipe|software|basic render driver|swrast|WARP rasterizer/i.test(adapter)){
    lose();
    throw Error('WebGL 2 reported a software renderer ('+adapter+').');
  }
  const precision=gl.getShaderPrecisionFormat(gl.VERTEX_SHADER,gl.HIGH_FLOAT);
  if(!precision||precision.precision<23){
    lose();
    throw Error('The WebGL vertex shader has insufficient floating-point precision.');
  }
  // Keep coefficients and iterates bound on six distinct texture units.
  // The two programs share bindings and can alternate without rebinding.
  const B=0,D=1,BASE=2,LIMITS=3,X=4,ZU=5;
  let xp,zp;
  try {
    xp=compile(gl,xShader,[B,BASE,ZU,ZU]);
    zp=compile(gl,zShader,[D,LIMITS,X,ZU]);
  } catch(error) {
    if(xp) gl.deleteProgram(xp.program);
    lose();
    throw error;
  }
  gl.enable(gl.RASTERIZER_DISCARD);
  const maxDim=gl.getParameter(gl.MAX_TEXTURE_SIZE);
  let closed=false,bound=null,spare=null;
  const sets=new Set();
  function verify(){
    if(closed||gl.isContextLost())throw Error('The WebGL graphics context was lost.');
    const code=gl.getError();
    if(code!==gl.NO_ERROR)throw Error('WebGL compute operation failed with error 0x'+code.toString(16)+'.');
  }
  async function waitIfOnWindow(){
    // In a worker, direct readback can wait for completion without blocking
    // rendering. On Window, yield to the event loop before polling a fence.
    if(!globalThis.document||!gl.fenceSync)return;
    const sync=gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE,0);
    if(!sync){verify();return;}
    gl.flush();
    try{
      let status;
      do{
        await new Promise(resolve=>setTimeout(resolve,0));
        if(closed)throw Error('WebGL context closed.');
        status=gl.clientWaitSync(sync,0,0);
      }while(status===gl.TIMEOUT_EXPIRED);
      if(status===gl.WAIT_FAILED)throw Error('WebGL synchronization failed.');
    }finally{if(!closed)gl.deleteSync(sync);}
  }
  function release(r){
    if(!sets.delete(r))return;
    r.textures.forEach(t=>gl.deleteTexture(t));
    r.buffers.forEach(b=>gl.deleteBuffer(b));
    if(bound===r)bound=null;
  }
  function close(){
    if(closed)return;
    closed=true;
    for(const r of sets)release(r);
    spare=null;
    gl.deleteProgram(xp.program);gl.deleteProgram(zp.program);lose();
  }
  function create(n,h,lanes){
    const r={n,h,lanes,textures:[],buffers:[],
      x:new Float32Array(n*lanes),zu:new Float32Array(4*h*lanes)};
    sets.add(r);
    bound=null;
    function texture(unit,width,height,format){
      const tex=gl.createTexture();
      r.textures[unit]=tex;
      gl.activeTexture(gl.TEXTURE0+unit);
      gl.bindTexture(gl.TEXTURE_2D,tex);
      gl.texStorage2D(gl.TEXTURE_2D,1,format,width,height);
      gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);
    }
    function buffer(bytes){
      const b=gl.createBuffer();r.buffers.push(b);
      gl.bindBuffer(gl.TRANSFORM_FEEDBACK_BUFFER,b);
      gl.bufferData(gl.TRANSFORM_FEEDBACK_BUFFER,bytes,gl.DYNAMIC_COPY);
      gl.bindBuffer(gl.TRANSFORM_FEEDBACK_BUFFER,null);
      return b;
    }
    try{
      texture(B,h,n*lanes,gl.R32F);
      texture(D,n,h*lanes,gl.R32F);
      texture(BASE,n,lanes,gl.R32F);
      texture(LIMITS,h,lanes,gl.RGBA32F);
      texture(X,n,lanes,gl.R32F);
      texture(ZU,h,lanes,gl.RGBA32F);
      r.xOut=buffer(r.x.byteLength);
      r.zuOut=buffer(r.zu.byteLength);
      verify();
      return r;
    }catch(e){release(r);throw e;}
  }
  function bind(r){
    if(bound===r)return;
    const {n,h}=r;
    r.textures.forEach((t,unit)=>{
      gl.activeTexture(gl.TEXTURE0+unit);
      gl.bindTexture(gl.TEXTURE_2D,t);
    });
    gl.useProgram(xp.program);gl.uniform1i(xp.width,h);gl.uniform1i(xp.stride,n);
    gl.useProgram(zp.program);gl.uniform1i(zp.width,n);gl.uniform1i(zp.stride,h);
    bound=r;
  }
  function upload(unit,w,h,format,data){
    gl.activeTexture(gl.TEXTURE0+unit);
    gl.texSubImage2D(gl.TEXTURE_2D,0,0,0,w,h,format,gl.FLOAT,data);
  }
  function dispatch(program,rows,lanes,target,unit,format){
    gl.useProgram(program);
    gl.bindBufferBase(gl.TRANSFORM_FEEDBACK_BUFFER,0,target);
    gl.beginTransformFeedback(gl.POINTS);
    gl.drawArrays(gl.POINTS,0,rows*lanes);
    gl.endTransformFeedback();
    gl.bindBufferBase(gl.TRANSFORM_FEEDBACK_BUFFER,0,null);
    gl.bindBuffer(gl.PIXEL_UNPACK_BUFFER,target);
    upload(unit,rows,lanes,format,0);
    gl.bindBuffer(gl.PIXEL_UNPACK_BUFFER,null);
  }
  function read(buffer,dest){
    gl.bindBuffer(gl.COPY_READ_BUFFER,buffer);
    gl.getBufferSubData(gl.COPY_READ_BUFFER,0,dest);
  }
  async function allocate(data){
    const {n,h,lanes=1}=data;
    if(closed)throw Error('WebGL context closed.');
    if(Math.max(n,h)*lanes>maxDim)throw Error('The problem exceeds this WebGL texture dimension limit ('+maxDim+').');
    // Reuse immutable storage at a stable horizon. All model parameters and
    // the initial (z,u) are replaced for every QP, even for the same shape.
    if(spare&&(spare.n!==n||spare.h!==h||spare.lanes!==lanes)){
      release(spare);spare=null;
    }
    const r=spare||create(n,h,lanes);
    spare=null;
    try{
      bind(r);
      upload(B,h,n*lanes,gl.RED,data.B);
      upload(D,n,h*lanes,gl.RED,data.D);
      upload(BASE,n,lanes,gl.RED,data.base);
      upload(LIMITS,h,lanes,gl.RGBA,data.bounds);
      upload(ZU,h,lanes,gl.RGBA,data.state);
    }catch(e){release(r);throw e;}
    let disposed=false,failed=false;
    return {
      kernel:'Transform feedback',
      dispose(){
        if(disposed)return;
        disposed=true;
        if(closed||failed||spare)release(r);
        else spare=r;
      },
      async step(count){
        if(disposed||closed)throw Error('WebGL solver has been released.');
        try{
          bind(r);
          for(let k=0;k<count;k++){
            dispatch(xp.program,n,lanes,r.xOut,X,gl.RED);
            dispatch(zp.program,h,lanes,r.zuOut,ZU,gl.RGBA);
          }
          await waitIfOnWindow();
          if(disposed||closed)throw Error('WebGL solver has been released.');
          read(r.xOut,r.x);read(r.zuOut,r.zu);
          gl.bindBuffer(gl.COPY_READ_BUFFER,null);
          verify();
          return {x:r.x,zu:r.zu};
        }catch(e){failed=true;throw e;}
      }
    };
  }
  return {backend:'WebGL 2 ADMM',adapter,software:false,close,allocate};
}
