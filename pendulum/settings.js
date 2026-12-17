const groups=[
 ['Initial conditions and limits','Tilt is relative to hanging. Every link starts at the same angle.',[
 ['tilt','Initial tilt (°)',-65,65],['velocity','Initial cart speed (m/s)',-20,20],['target','Goal position (m)',-12,12],['rail','Half rail (m)',.01,25],['speed','Cart speed (m/s)',.01,35],['spin','Angular rate (rad/s)',.01,25],['force','Force (N)',.05,2000],['slew','Force rate (N/s)',.1,20000]]],
 ['Terminal tolerances','Absolute limits on the last state of the open-loop swing. Tighter limits can make a changed mesh difficult to initialize.',[
 ['cartTol','Cart position (m)',1e-7,1],['angleTol','Each angle (°)',1e-6,10],['speedTol','Cart speed (m/s)',1e-7,2],['spinTol','Each rate (rad/s)',1e-7,2]]],
 ['Open-loop objective','Multipliers on the three running penalties. Raising one can increase another cost.',[
 ['velocityWeight','Velocity weight',.001,100],['effortWeight','Force weight',.001,100],['slewWeight','Force-rate weight',.001,100]]],
 ['Plant and disturbances','Actual mass, length and drag are unknown to the optimizer. Each state diffusion amplitude multiplies √Δt and a standard normal draw. Motor noise is the force deviation per held command. Push cart adds the chosen velocity once.',[
 ['mass','Tip mass ratio',.25,3],['length','Length ratio',.25,3],['drag','Cart drag (N·s/m)',0,10],['kick','Push (m/s)',0,10],['positionNoise','Cart (m/√s)',0,.5],['orientationNoise','Angles (°/√s)',0,30],['stateNoise','Speed ((m/s)/√s)',0,2],['angleNoise','Rates ((°/s)/√s)',0,90],['inputNoise','Actuator σ (N)',0,50],['seed','Noise seed',0,4294967295,1]]],
 ['Sensors and estimation','Independent standard deviations per reading. Angles and rates share the same profile across links. Filtered mode estimates the state, mass ratio, length ratio and drag.',[
 ['cartSensor','Cart σ (m)',0,.5],['angleSensor','Angle σ (°)',0,30],['speedSensor','Speed σ (m/s)',0,2],['rateSensor','Rate σ (°/s)',0,90]]],
 ['Numerical settings','One SQP iteration solves one local QP. A capped direction is tested on the nonlinear model. Longer look-ahead and more iterations can miss deadlines.',[
 ['outer','Nominal SQP steps',1,60,1],['perStep','SQP steps per replan',1,15,1],['nominalCap','Nominal QP iterations',1,10000,1],['inner','Live QP iterations',1,10000,1],['tolerance','QP tolerance',1e-8,.1],['rho','ADMM penalty ρ',.00001,100],['trust','Step cap Δ (N)',.01,100]]]
];
export const basic=['engine','samples','seconds','hold','horizon'];
const $=key=>document.getElementById(key);
export function options(current,commit){
  const fields=groups.flatMap(g=>g[2]);
  $('optionGroups').innerHTML=groups.map(([name,info,rows],i)=>'<details'+(i===3?' open':'')+'><summary>'+name+'</summary><p class="help">'+info+'</p><div class="pair">'+rows.map(([k,label,min,max,step='any'])=>'<label>'+label+'<input id="'+k+'" type="number" required min="'+min+'" max="'+max+'" step="'+step+'"></label>').join('')+'</div>'+(i===4?'<label style="margin-top:1rem"><input type="checkbox" id="filter"> Use augmented Kalman filter</label>':'')+'</details>').join('');
  $('more').onclick=()=>{
    const c=current();
    for(const [key] of fields)$(key).value=c[key];
    $('filter').checked=c.filter;
    $('advanced').showModal();
  };
  $('ideal').onclick=()=>{
    for(const id of ['positionNoise','orientationNoise','stateNoise','angleNoise','inputNoise','angleSensor','cartSensor','speedSensor','rateSensor','drag'])$(id).value=0;
    $('mass').value=1;$('length').value=1;
    for(const section of $('optionGroups').querySelectorAll('details'))if(section.querySelector('#angleSensor'))section.open=true;
  };
  $('options').addEventListener('invalid',e=>{e.target.closest('details').open=true},true);
  $('options').onsubmit=e=>{
    e.preventDefault();
    const patch=Object.fromEntries(fields.map(([id])=>[id,+$(id).value]));
    patch.filter=$('filter').checked;
    $('advanced').close();commit(patch);
  };
  $('dismiss').onclick=()=>$('advanced').close();
}
