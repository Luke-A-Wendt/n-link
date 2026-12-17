<main class="wrap console" id="main">
 <div class="lead">
  <div><h1>Swing-up stabilizer</h1><p>Drag the cart or any joint and release. Pull farther for a stronger push.</p></div>
  <div class="chainSelect"><span id="chain-label">Links</span><div id="links" role="group" aria-labelledby="chain-label"></div></div>
 </div>
 <noscript>Enable JavaScript for live feedback control. The technical notes work without it.</noscript>
 <section class="rig card" id="arena" aria-label="Interactive pendulum">
  <div class="rigHead">
   <div class="live-switches" role="group" aria-label="Live controls">
    <label><input type="checkbox" role="switch" id="noiseSwitch" checked autocomplete="off">Noise</label>
    <label><input type="checkbox" role="switch" id="pathSwitch" checked autocomplete="off">Path</label>
    <label title="Estimate velocities from positions and angles. Switch off to use direct velocity sensors."><input type="checkbox" role="switch" id="observerSwitch" aria-describedby="observerHelp" checked autocomplete="off">Observer</label>
   </div>
   <div class="live-status"><span id="statusLamp"></span><b id="mode" role="status">Starting</b></div>
   <div class="run-tools">
    <button type="button" id="pause" title="Pause or resume the controller" disabled><svg viewBox="0 0 20 20" aria-hidden="true"><path class="bars" d="M6 4v12M14 4v12"/><path class="play" d="M5 3l11 7-11 7z"/></svg><span id="playText">Pause</span></button>
    <button type="button" id="hang" title="Restart from hanging with a fresh seed" disabled><svg viewBox="0 0 20 20" aria-hidden="true"><path d="M3 8a7 7 0 1 1 .5 5M3 3v5h5"/></svg>Restart</button>
   </div>
  </div>
  <svg id="stage" aria-label="Drag any joint, the tip or the cart. With a node focused, press an arrow key to push. Hold Shift for a stronger push." viewBox="0 0 840 412" role="group"></svg>
  <div id="rig-message" role="status" hidden></div>
 </section>
 <details id="config">
  <summary><svg aria-hidden="true" viewBox="0 0 24 24"><path d="M2 7h4m5 0h11M2 17h11m5 0h4"/><circle cx="8.5" cy="7" r="2.5"/><circle cx="15.5" cy="17" r="2.5"/></svg>Config</summary>
  <div class="config-body">
   <div class="quick">
    <div class="keys">
     <span class="key moving">Tip trail</span>
     <span class="key dashed">Planned path</span>
    </div>
    <button id="upright" title="Restart at the unstable upright equilibrium" disabled>Set upright</button>
   </div>
   <details id="noisePanel">
    <summary>Noise</summary>
    <div class="config-inner" id="noise">
     <div id="mixer"></div>
     <div class="seed-controls">
      <h2>Trial seed</h2>
      <p>The Noise switch mutes all channels. Switch it back on to restore your levels, or edit a channel here to turn it on individually.</p>
      <div class="trial-seed">
      <label for="trialSeed">Seed</label><input type="number" id="trialSeed" min="0" max="4294967295" step="1" value="1024" disabled>
      <button type="button" id="repeatSeed" title="Restart from hanging with the entered seed" disabled>Run</button>
      <button type="button" id="newSeed" title="Restart from hanging with a new seed" disabled>New trial</button>
    </div>

      <p>Restart and New trial draw fresh seeds. Run reuses a seed for the same disturbances and search proposals. Solver timing can still change the motion.</p>
      <a href="math.html#live-independent-disturbances-in-the-live-controller">Noise equations</a>
     </div>
    </div>
   </details>
   <details id="plantPanel">
    <summary>Plant</summary>
    <div class="config-inner" id="plant">
    <div class="line"><h2>Model parameters</h2><button class="link" id="restorePlant">Preset</button></div>
    <p id="observerHelp">Observer on estimates cart speed and every link’s angular velocity from position and angle measurements. Off uses the velocity sensors directly.</p>
    <p><a href="math.html#live-velocity-observer">Velocity observer equations</a> · Compare errors in Live signals → Rates.</p>
    <div id="physical"></div>
    <label class="toggle"><input type="checkbox" id="filter" checked> Filter positions and adapt the model</label>
    <p id="parameters"></p>
    </div>
   </details>
   <details id="solverPanel">
    <summary>Solver <span id="chip">Checking GPU…</span></summary>
    <div class="config-inner" id="solver">
    <div class="line"><h2>Control loop</h2><button class="link" id="retry">Retry GPU</button></div>
    <label>Solver preference<select id="engine">
      <option value="auto">GPU ADMM · Auto</option><option value="webgpu">WebGPU · ADMM</option><option value="webgl">WebGL 2 · ADMM</option><option value="cpu">CPU · Ipopt WASM</option>
    </select></label>
    <div class="engine-note" id="deviceNote">
     <strong id="active" role="status">Checking GPU</strong>
     <p id="route"></p><p id="reason"></p>
     <button type="button" class="link" id="useIpopt" hidden>Use CPU Ipopt instead</button>
    </div>
    <div class="pair">
      <label>QP moves<select id="horizon"><option value="0">Auto</option><option>8</option><option>12</option><option>16</option><option>22</option><option>26</option><option>32</option><option value="48">Up to 48</option></select></label>
      <label>Iteration cap<select id="budget"><option>16</option><option>32</option><option selected>64</option><option>96</option><option>160</option><option>256</option></select></label>
    </div>
    <p id="resolution"></p>
    <p>ADMM runs its iterations on WebGPU or WebGL 2. The nonlinear planner runs at every sample, including when graphics are unavailable. Ipopt requires manual selection.</p>
    <p>For a separate finite swing with a stored reference, open the <a href="planner.html" id="planningLink">trajectory planner</a>.</p>
    </div>
   </details>
   <details id="valuesPanel">
    <summary>Live values</summary>
    <section class="report" id="metrics" aria-label="Current values">
  <div><span>Upright error</span><b id="tilt">—</b><small id="rate">Maximum over links</small></div>
  <div><span>Cart position</span><b id="pos">—</b><small id="velocity">—</small></div>
  <div><span>Applied force</span><b id="rigForce">—</b><small id="impulse-log">No impulses yet</small></div>
  <div><span>Time</span><b id="clock">0.0 s</b><small id="holdTime"></small></div>
  <div><span>Replan time</span><b id="latency">—</b><small id="timeBudget">—</small></div>
  <div><span id="totalLabel">Completed QPs</span><b id="total">—</b><small id="missed">—</small></div>
 </section>

    <p class="eventline" id="stateNote">Loading the dynamics…</p>
   </details>
   <details id="signalsPanel">
    <summary>Live signals</summary>
    <div id="scope"></div>
   </details>
   <details id="activityPanel">
    <summary>Controller activity</summary>
    <div class="runtime">
  <dl>
   <div><dt>Command rate</dt><dd id="hz">—</dd></div>
   <div><dt>Prediction window</dt><dd id="window">—</dd></div>
   <div><dt>Last QP</dt><dd id="latest">—</dd></div>
   <div><dt>Primal / stationarity</dt><dd id="residuals">—</dd></div>
   <div><dt>GPU QPs on time</dt><dd id="gpuQPs">0</dd></div>
   <div><dt>GPU iterations</dt><dd id="gpuIterations">0</dd></div>
   <div><dt>GPU readbacks</dt><dd id="gpuCopies">0</dd></div>
   <div><dt>Last solver</dt><dd id="lastEngine">—</dd></div>
   <div><dt>Impulses</dt><dd id="impacts">0</dd></div>
   <div><dt>MPC updates</dt><dd id="returns">0</dd></div>
   <div><dt>Velocity source</dt><dd id="velocitySource">—</dd></div>
   <div><dt>Rail contacts</dt><dd id="contacts">0</dd></div>
   <div><dt>Above target speed</dt><dd id="over">0 samples</dd></div>
  </dl>
  <p id="health"></p>
  <p>Every chain uses the same disturbance settings. Longer chains may fall during swing-up. Use Set upright to test balance alone. The rail stops are physical. Speed limits are soft penalties in the live optimizer.</p>
     <a href="docs/live.html">Live control equations</a>
    </div>
   </details>
   <footer><div><a href="planner.html">Planner</a><a href="https://github.com/Luke-A-Wendt/n-link">GitHub</a></div><div><a href="SOURCE.md">Source notes</a><a href="solver/ipopt-runtime/NOTICE.txt">Runtime licenses</a></div></footer>
  </div>
 </details>
</main>
