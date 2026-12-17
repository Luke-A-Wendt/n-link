// The physical bounds are attained at the rail stops with all links
// pointing directly outwards, or with the entire chain vertical.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {rig} from '../../pendulum/rig.js';

const markup=readFileSync(new URL('../always.inc',import.meta.url),'utf8');
const viewport=markup.match(/<svg id="stage"[^>]*viewBox="([^"]+)"/)[1];
assert.equal(viewport,'0 0 840 412');
const widths=[280,320,390,440,530,609,610,1024,1440];
let poses=0,cropped=0;
for(let n=1;n<=7;n++)for(const length of [.7,1,1.3]){
  const rail=2.1+.45*n,force=22*n+5;
  const model=rig({live:true,links:n,rail,force,length,target:0,targetLength:length});
  assert(!model.background.includes('stroke-dasharray'));
  assert(model.background.includes('>Goal</text>'));
  assert(model.background.includes('r="5" fill="#fff"'));
  for(const pos of [-rail,0,rail]){
    const a=+model.points([pos,...Array(n).fill(0)],length)[0][0].toFixed(2);
    assert(model.background.includes('points="'+a+',242 '+a+',249"'));
  }
  const origin=model.points([0,...Array(n).fill(0)],length)[0];
  assert.deepEqual(origin,[420,212]);
  for(const cart of [-rail,0,rail])for(let i=0;i<64;i++){
    const state=[cart,...Array(n).fill(i*Math.PI/32)];
    const points=model.points(state,length);
    for(const width of widths){
      const frame=model.frame(width);
      if(width>=610)assert.equal(frame,viewport);
      const [left,,span]=frame.split(' ').map(Number);
      assert.equal((origin[0]-left)*width/span,width/2);
      if(width<=440)assert(840/span>=1.4);
      assert(points[0][0]-38>=left&&points[0][0]+38<=left+span);
      if(width<=440&&points.some(([a])=>a<left||a>left+span))cropped++;
      if(!cart)assert(points.every(([a])=>a>=left&&a<=left+span));
    }
    // The glow around the tip has radius 18. The link endpoints bound
    // each intervening segment. Horizontal force glyphs extend by 153.
    points.forEach(([x,y],index)=>{
      const rx=index?18:155,ry=index?18:25;
      assert(x>=rx&&x<=840-rx&&y>=ry&&y<=412-ry);
    });
    poses++;
  }
}
assert(cropped>0);
console.log('Centered mobile and desktop frames verified for',poses,'poses at',widths.length,'widths.');
