<main id="main" class="wrap">
 <div class="lead"><div><h1>Pendulum swing-up</h1><p>Drive the cart to lift the chain, then hold every link upright.</p></div>
  <div class="chainSelect"><span id="chain-label">Links</span><div id="links" role="group" aria-labelledby="chain-label"></div></div>
 </div>
 <noscript>Enable JavaScript to run the local solvers. The mathematical notes work without it.</noscript>
 <div class="workspace">
  <section class="rig card" id="lab" aria-label="Swing-up apparatus">
   <div class="rigHead"><div><span id="statusLamp"></span><b id="mode">Preparing model</b></div><span id="clock">0.00 s</span></div>
   <svg id="stage" viewBox="0 0 840 412" role="img" aria-label="Cart, linked pendulums, goal and predicted tip motion"></svg>
   <div class="keys"><span class="key moving" id="tipKey">Tip path</span><span class="key dashed" id="pathKey">Planned path</span><label id="ghostLabel" hidden><input id="ghost" type="checkbox" checked>Fixed commands</label><span class="readForce" id="forceRead"></span></div>
   <div class="scrub"><input id="seek" type="range" min="0" value="0" max="140" disabled aria-label="Review state at sample"><span id="stepRead">Sample 0</span></div>
   <div class="transport">
    <button id="play" class="darkButton" disabled>Play</button>
    <button id="back" class="square" aria-label="Previous sample" title="Previous sample" disabled><svg viewBox="0 0 20 20"><path d="M5 4v12m10-12L7 10l8 6Z"/></svg></button>
    <button id="step" class="square" aria-label="Next sample" title="Advance one sample" disabled><svg viewBox="0 0 20 20"><path d="M15 4v12M5 4l8 6-8 6Z"/></svg></button>
    <select aria-label="Playback speed" id="pace"><option value=".25">¼×</option><option value=".5">½×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="0">Fastest</option></select>
    <button id="push" disabled title="Applies a velocity impulse at the end of the next interval">Push cart</button>
   </div>
  </section>
  <section class="settings card">
   <div class="line"><h2>Controller</h2><button id="reset" class="link">Reset preset</button></div>
   <form id="settings"><fieldset id="controls" disabled>
    <label>Quadratic solver<select id="engine"><option value="gpu">GPU ADMM · Auto</option><option value="webgl">ADMM · WebGL 2</option><option value="webgpu">ADMM · WebGPU</option><option value="cpu">Ipopt · CPU (WASM)</option></select></label>
    <small class="help" id="plannerDevice" role="status">Checking graphics…</small>
    <div class="pair"><label>Samples<input id="samples" required type="number" min="6" max="512" step="1"></label><label>Swing time (s)<input id="seconds" required type="number" min="1" max="40" step="any"></label></div>
    <div class="pair"><label>Look-ahead (steps)<input id="horizon" required type="number" min="1" max="511" step="1"></label><label>Upright hold (s)<input id="hold" required type="number" min="0" max="12" step="any"></label></div>
    <div id="interval">Loading the reference…</div>
    <button id="more" type="button"><svg viewBox="0 0 20 20"><path d="M2 5h6m4 0h6M2 15h10m4 0h2"/><circle cx="10" cy="5" r="2"/><circle cx="14" cy="15" r="2"/></svg>Limits, costs &amp; noise</button>
   </fieldset></form>
   <div class="actions">
    <button id="run" class="main" disabled><svg viewBox="0 0 20 20"><path d="M5 3v14l11-7Z" fill="currentColor"/></svg>Run live MPC</button>
    <button id="plan" disabled>Solve open loop</button>
    <button id="stop" class="danger" hidden>Stop run</button>
   </div>
   <div class="help" id="actionHint">MPC solves the open-loop swing first, then revises the force after every measurement.</div>
  </section>
 </div>
 <div id="status" role="status">Loading the local simulation…</div>
 <section class="report card" id="score" aria-label="Operating values"></section>
 <section id="loop" class="card panel" hidden>
  <div class="line"><h2>Live replan</h2><span class="tag" id="backend"></span></div>
  <div id="timingStats"></div>
  <div class="loopgrid">
   <div><div class="line"><h3>Control time</h3><span id="deadline"></span></div>
    <svg id="timings" viewBox="0 0 460 120" role="img" aria-label="Replan wall times, target and missed deadlines"></svg>
    <p id="timingNote"></p></div>
   <div><div class="line"><h3>Force horizon</h3><span id="forecastLabel"></span></div>
    <svg id="commands" viewBox="0 0 460 120" role="img" aria-label="Shifted previous plan and recomputed commands"></svg>
    <p><span class="key old">Shifted plan</span><span class="key updated">New plan</span></p></div>
   <div><div class="line"><h3>Inner QP</h3><span id="attempt"></span></div>
    <svg id="residuals" viewBox="0 0 460 120" role="img" aria-label="Log-scale primal violation, stationarity and splitting residuals"></svg>
    <p id="qpNote"></p></div>
  </div>
  <div id="detail" class="help"></div>
 </section>
 <div id="plots"></div>
 <section class="card panel" id="checks" hidden>
  <div class="line"><h2>Open-loop verification</h2><span id="verdict" class="tag"></span></div>
  <p id="checkpoint"></p>
  <div class="verifygrid"><div id="audit"></div><div id="cost"></div></div>
  <details><summary>Numerical tolerances and continuity</summary>
   <p>The rail, cart speed and angular rate must pass at every RK4 substep endpoint. Force and its sampled change are bounded, including the return to zero. Positions and angles evolve from the previous state with no wrapping, clipping or terminal snap. The dynamics defect is the largest component error on re-integrating each interval. The half-step comparison estimates local integration sensitivity. Neither test proves continuous-time feasibility.</p>
   <p>The terminal box applies to the nominal swing. MPC tracks it with a finite moving horizon. Sensor errors affect the controller’s estimate. Disturbances can move the true plant outside the target or limits. A sampled limit violation halts feedback.</p>
  </details>
  <div class="footact"><a href="docs/control.html">Read the formulation</a><button id="download" class="link">Export run (.json)</button></div>
 </section>
 <section class="panel card" id="trials">
  <div class="line"><h2>Disturbance trials</h2><a href="docs/mpc.html#measuring-performance">Test protocol</a></div>
  <p>Repeat the current swing with consecutive noise seeds. Each trial compares live feedback and fixed commands under the same physical disturbances. Scale all nine noise settings together while keeping the plant mismatch fixed.</p>
  <div class="trialSetup">
   <label>Trials<select id="trialsN"><option value="3">3</option><option value="5">5</option><option value="10">10</option><option value="20">20</option></select></label>
   <label>Noise scale<select id="multiplier"><option value="0">0×</option><option value="0.001">0.001×</option><option value="0.01">0.01×</option><option value="0.1">0.1×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="5">5×</option><option value="10">10×</option><option value="50">50×</option></select></label>
   <label><input type="checkbox" id="trialPush" checked> <span id="kickLabel">Include a push</span></label>
   <button id="trialRun" type="button" disabled>Run trials</button><button id="trialCancel" type="button" class="danger" hidden>Stop trials</button>
  </div>
  <p id="trialStatus" role="status">The nominal solve runs once. Trials run at full speed without playback.</p>
  <div id="trialReport"></div>
  <p class="help">A pass requires every command, no sampled physical limit violations and a final error of at most 2° on each link. Interrupted trials report errors over the completed prefix. The last angle column uses the largest absolute error.</p>
 </section>
 <section class="readingLinks"><h2>How it works</h2>
  <div><a href="docs/mechanics.html">Chain dynamics<small>Mass matrix, energy and integration</small></a><a href="docs/control.html">Open-loop SQP<small>Cost, hard bounds and line search</small></a><a href="docs/mpc.html">Feedback control<small>Estimation, noise and replanning</small></a><a href="docs/ipopt.html">Ipopt<small>Interior-point steps in WASM</small></a><a href="docs/admm.html">ADMM<small>GPU splitting and projection</small></a></div>
 </section>
</main>
<dialog id="advanced" aria-labelledby="adv-title">
 <form id="options"><div class="line"><h2 id="adv-title">Experiment settings</h2><button id="dismiss" type="button" class="link">Cancel</button></div>
  <p class="help">Changes apply to the selected chain. A new solve starts from the hanging configuration.</p>
  <div id="optionGroups"></div>
  <div class="line save"><button id="ideal" type="button">Ideal plant</button><button type="submit" class="main">Apply settings</button></div>
 </form>
</dialog>
