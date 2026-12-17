// Reject known fallback devices both at selection and at actual use. A
// browser may mask the adapter string. In that case we can verify execution
// of a graphics kernel but cannot attest to the physical device.
export const software=info=>Boolean(info.software||info.isFallbackAdapter||
  /swiftshader|llvmpipe|softpipe|lavapipe|software|basic render driver|swrast|warp rasterizer/i.test(info.adapter||''));
export const labels={webgpu:'WebGPU ADMM',webgl:'WebGL 2 ADMM',cpu:'Ipopt WASM'};
export function hardware(info){
  if(software(info))throw Error('Software renderer rejected ('+(info.adapter||'fallback device')+').');
}
