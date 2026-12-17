<noscript><p><a href="planner.html?links=3">Open the three-link planner</a> in a browser with JavaScript enabled to recalculate the grid.</p></noscript>
<form hidden class="grid-example" id="gridExample" aria-label="Calculate the planning grid">
  <div class="grid-fields">
    <label>Links<input type="number" name="links" min="1" max="7" step="1" required value="3"></label>
    <label>Samples<input type="number" name="samples" min="6" max="512" step="1" required value="141"></label>
    <label>Duration (s)<input type="number" name="seconds" min="1" max="40" step="any" required value="14"></label>
    <label>Look-ahead<input type="number" name="horizon" min="1" max="140" step="1" required value="22"></label>
  </div>
  <div class="grid-time" aria-hidden="true"><div id="gridPreview"></div></div>
  <div class="grid-times"><span>0 s</span><span>Window <b id="gridSpan">2.2 s</b></span><span id="gridTotal">14 s</span></div>
  <dl class="grid-values" aria-live="polite">
    <div><dt>State dimension</dt><dd id="gridSize">8</dd></div>
    <div><dt>Forces</dt><dd id="gridForces">140</dd></div>
    <div><dt>Sample period</dt><dd id="gridDt">100 ms</dd></div>
    <div><dt>Net work</dt><dd id="gridWork">117.72 J</dd></div>
  </dl>
  <p id="gridError" role="status" hidden></p>
  <div class="grid-actions"><a href="planner.html?links=3&amp;samples=141&amp;seconds=14&amp;horizon=22" id="gridLink">Open this grid in the planner</a><button type="reset">Reset</button></div>
</form>
