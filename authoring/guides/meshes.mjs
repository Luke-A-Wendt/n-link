// Confirm the browser initializer and the independent nonlinear audit
// at both coarser and finer sampling, using the original 14 s duration.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {preset,audit} from '../../pendulum/config.js';
import {seedPlan,problem} from '../../pendulum/control-model.js';

const sizes=[71,101,121,140,141,142,161,181,211,281];
for(let links=1;links<=7;links++){
  const path=new URL('../../pendulum/guides/'+links+'.json',import.meta.url);
  const guide=JSON.parse(readFileSync(path,'utf8'));
  const options=preset(links,guide);
  for(const samples of sizes){
    const model=problem({...options,samples},guide);
    const plan=seedPlan(model),report=audit(model,plan);
    assert.equal(plan.states.length,samples);
    assert.equal(plan.controls.length,samples-1);
    assert(report.pass,JSON.stringify({links,samples,failures:report.rows.filter(r=>!r.pass)}));
  }
  console.log(links+' links passed '+sizes.length+' mesh checks');
}
