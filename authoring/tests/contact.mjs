// Run node authoring/tests/contact.mjs. All impulses below are in N·s.
import assert from 'node:assert/strict';
import {makePlant} from '../../pendulum/plant.js';
import {advance} from '../../pendulum/contact.js';
import {instruments} from '../../pendulum/instruments.js';
import {configuration,continuous} from '../../pendulum/continuous.js';

const errors={},counts={};
function check(key,delta,limit=2e-11){
  const error=Math.abs(delta);
  assert(error<=limit,key+' residual '+error+' exceeds '+limit);
  errors[key]=Math.max(errors[key]||0,error);
  counts[key]=(counts[key]||0)+1;
}
const dot=(x,y)=>x.reduce((a,b,i)=>a+b*y[i],0);
const zeros=n=>Array(n).fill(0);

// Evaluate energy and all generalized momenta by Cartesian kinematics.
// No production Jacobian, mass matrix or contact impulse formula is used.
function system(x,{massScale:m,lengthScale:l}){
  const d=x.length/2,I=m*l*l,nu=x.slice(d);
  let X=nu[0],Y=0,V=0,T=X*X/2,y=0;
  const p=[X,...zeros(d-1)],J=[[1,0]],vel=[[X,Y]];
  for(let i=1;i<d;i++){
    const t=[-l*Math.sin(x[i]),l*Math.cos(x[i])];J.push(t);
    X+=nu[i]*t[0];Y+=nu[i]*t[1];y-=t[0];
    vel.push([X,Y]);
    V+=m*9.81*y;T+=m*(X*X+Y*Y)/2+I*nu[i]*nu[i]/2;
    p[i]+=I*nu[i];
    for(let j=0;j<=i;j++)p[j]+=m*dot([X,Y],J[j]);
  }
  return {T,E:T+V,p,J,vel};
}

for(let n=1;n<=7;n++){
  const d=n+1,L=1.25;
  for(const params of [{massScale:1,lengthScale:1,drag:0},{massScale:1.27,lengthScale:.89,drag:.21}]){
    const plant=makePlant(n,params);
    for(let k=0;k<10;k++){
      const x=Object.freeze([.1,...Array.from({length:n},(_,j)=>Math.sin(k+j)*4),
        ...Array.from({length:d},(_,j)=>Math.cos(k*j+.8))]);
      const a=system(x,params);
      for(let node=0;node<=n;node++){
        const target=node||'cart';
        const j=[1.1*Math.sin(k+.6),-.75*Math.cos(2*k)];
        const z=plant.impulse(x,{target,jx:j[0],jy:j[1]});
        if(node===n)assert.deepEqual(z,plant.impulse(x,{target:'tip',jx:j[0],jy:j[1]}));
        assert.notEqual(x,z);assert.deepEqual(x.slice(0,d),z.slice(0,d));
        const b=system(z,params);
        for(let i=0;i<d;i++){
          const load=i<=node?dot(a.J[i],j):0;
          check('momentum',b.p[i]-a.p[i]-load);
        }
        check('work',b.E-a.E-.5*(dot(a.vel[node],j)+dot(b.vel[node],j)));
        const back=plant.impulse(z,{target,jx:-j[0],jy:-j[1]});
        back.forEach((v,i)=>check('inverse',v-x[i]));
      }
      assert.deepEqual(plant.impulse(x,{target:'cart',jx:0,jy:4}),x);
      const flight=advance(plant,x,.7,.1,L);
      assert.equal(flight.contacts,0);
      assert.deepEqual(flight.state,plant.step(x,.7,.1));
      for(const side of [-1,1]){
        const incoming=x.slice();incoming[0]=side*L;incoming[d]=side*2.1;
        const wall=advance(plant,incoming,0,0,L);
        assert.equal(wall.contacts,1);assert.equal(wall.state[d],0);
        assert.deepEqual(wall.state.slice(0,d),incoming.slice(0,d));
        const before=system(incoming,params),after=system(wall.state,params);
        const J=after.p[0]-before.p[0];
        assert(J*side<0&&after.E<before.E);
        check('impact loss',after.E-before.E-.5*incoming[d]*J);
        for(let j=1;j<d;j++)check('angular momentum',after.p[j]-before.p[j]);
        const leaving=incoming.slice();leaving[d]*=-1;
        assert.deepEqual(advance(plant,leaving,0,0,L),{state:leaving,contacts:0});
        const outside=leaving.slice();outside[0]+=side*.01;
        assert.deepEqual(advance(plant,outside,0,0,L),{state:leaving,contacts:1});
      }
    }

    // While resting at either wall, a compressive load cannot do work.
    for(const side of [-1,1]){
      let x=[side*L,...Array.from({length:n},(_,j)=>-1.55-.015*j),...zeros(d)];
      const e=system(x,params).E;
      for(let i=0;i<60;i++){
        const r=advance(plant,x,side*100,.005,L);
        assert.equal(r.contacts,1);x=r.state;
        assert.equal(x[0],side*L);assert.equal(x[d],0);
      }
      check('held energy',system(x,params).E-e,5e-8);
      const release=advance(plant,x,-side*100,.01,L);
      assert.equal(release.contacts,0);
      assert(side*release.state[d]<0&&Math.abs(release.state[0])<L);
    }
  }
  const plant=makePlant(n);
  const upright=[0,...Array(n).fill(Math.PI/2),...zeros(d)];
  for(let node=1;node<n;node++){
    const z=plant.impulse(upright,{target:node,jx:1});
    // A free downstream hinge has zero generalized impulse but its
    // absolute angular velocity changes via coupling to the other links.
    assert(Math.abs(z[d+node+1])>1e-4);
  }
  // Apply all nodes inside one hold. Check event identity and timing in
  // the live plant, then predict that same measured interval in the filter.
  const o=configuration(n),{c,levels}=o;
  o.plant={massScale:1,lengthScale:1,drag:0};
  levels.input=0;levels.process.fill(0);levels.sensor.fill(0);
  const feedback=Object.assign(()=>assert.fail('Unexpected QP'),{available:()=>false});
  const ctrl=continuous(o,feedback,{wall:false,initial:'up'});
  await ctrl.control();
  const force=ctrl.status.force,events=[];
  let expected=upright,from=0;
  for(const target of ['x',0,-1,n+1,.5,null,NaN]){
    assert.throws(()=>plant.impulse(upright,{target,jx:.2}),RangeError);
    assert.equal(ctrl.tap({target,jx:.2},0),false);
  }
  for(let j=1;j<=n;j++){
    const at=c.dt*j/d,event={target:j,jx:.03*Math.cos(j),jy:.04*Math.sin(j),at};
    expected=plant.impulse(plant.step(expected,force,at-from),event);
    assert(ctrl.tap(event,at));
    assert.deepEqual(ctrl.stateAt(at),expected);
    events.push(event);from=at;
  }
  expected=plant.step(expected,force,c.dt-from);
  ctrl.finish();
  assert.deepEqual(ctrl.status.x,expected);
  assert.equal(ctrl.status.impacts,n);
  const filter=instruments(c);filter.reset(upright);
  const obs=filter.observe(expected,force,levels,events);
  assert(obs.filtered);
  for(const delta of obs.innovation)check('joint prediction',delta);
  await ctrl.control();
  assert.deepEqual(ctrl.status.estimate,expected);
  assert.deepEqual(ctrl.status.parameters,[1,1,0]);
  ctrl.dispose();
  // A rigid vertical assembly coasts exactly to the wall 10 ms into
  // a 15 ms step. Explicitly splitting there must match event handling.
  for(const side of [-1,1]){
    const x=[side*(L-.01),...Array(n).fill(Math.PI/2),side,...zeros(n)];
    const whole=advance(plant,x,0,.015,L);
    const a=advance(plant,x,0,.01,L),b=advance(plant,a.state,0,.005,L);
    assert(whole.contacts>0&&Math.abs(whole.state[0])<=L);
    b.state.forEach((v,i)=>check('split collision',v-whole.state[i],2e-9));
  }
}
// Intermediate joint and free-tip examples in the mechanics chapter.
const two=makePlant(2),vertical=[0,Math.PI/2,Math.PI/2,0,0,0];
for(const [target,rates] of [[1,[.25,-.25,.25]],[2,[.125,-.125,-.375]]]){
  const z=two.impulse(vertical,{target,jx:1});
  rates.forEach((v,i)=>check('two links',z[3+i]-v));
}
const p=makePlant(1),top=[0,Math.PI/2,0,0];
for(const target of ['cart','tip']){
  const change=p.impulse(top,{target,jx:1});
  check('one link',change[2]-(target==='cart'?2:1)/3);
  check('one link',change[3]-(target==='cart'?1:-1)/3);
}
// The free endpoint is inside the rail after a rapid reversal, but the
// intervening collision dissipates energy and changes the end velocity.
const near=[.999,Math.PI/2,1,0];
const free=p.step(near,-150,.02),hit=advance(p,near,-150,.02,1);
assert(free[0]<1&&p.step(near,-150,.005)[0]>1);
assert.equal(hit.contacts,1);assert(hit.state[0]<1);
assert(Math.abs(hit.state[2]-free[2])>.5);
assert.throws(()=>p.impulse(top,{target:'cart',jx:NaN}),RangeError);
assert.throws(()=>p.impulse(top,{target:'handle',jx:0}),RangeError);
assert.throws(()=>advance(p,top,0,.2,-1),RangeError);
for(const key in errors)console.log(key,counts[key],'checks, worst',errors[key].toExponential(3));
console.log('Impulse, contact and release checks passed for 1–7 links.');
