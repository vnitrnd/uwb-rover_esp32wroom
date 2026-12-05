/* How it works: the ranging error calculator and the animated radio timetable. */
(function () {
  const C = 299792458;

  /* ---------- two-way ranging calculator ---------- */
  const calc = document.getElementById('twr-calc');
  if (calc) {
    const d = calc.querySelector('[name=d]'), rep = calc.querySelector('[name=rep]'), ppm = calc.querySelector('[name=ppm]'), corr = calc.querySelector('[name=corr]');
    const o = k => calc.querySelector(`[data-o="${k}"]`);
    const run = () => {
      const dist = +d.value, treply = +rep.value * 1e-3, eps = +ppm.value * 1e-6;
      const tof = dist / C;
      const tround = 2 * tof + treply;                       // measured by the tag's clock (taken as exact)
      const treplyMeasured = treply * (1 + eps);              // measured by the anchor's clock, which runs fast by eps
      const tofNaive = (tround - treplyMeasured) / 2;
      const tofCorr = (tround - treplyMeasured / (1 + eps)) / 2;
      const est = (corr.checked ? tofCorr : tofNaive) * C;
      o('dv').textContent = dist.toFixed(2) + ' m';
      o('rv').textContent = (+rep.value).toFixed(0) + ' ms';
      o('pv').textContent = (+ppm.value > 0 ? '+' : '') + (+ppm.value).toFixed(0) + ' ppm';
      o('tof').textContent = (tof * 1e9).toFixed(2) + ' ns';
      o('round').textContent = (tround * 1e3).toFixed(6) + ' ms';
      o('est').textContent = est.toFixed(2) + ' m';
      const err = est - dist;
      o('err').textContent = (err >= 0 ? '+' : '') + (Math.abs(err) < 1 ? (err * 100).toFixed(1) + ' cm' : err.toFixed(2) + ' m');
      o('err').style.color = Math.abs(err) > 0.1 ? 'var(--danger)' : 'var(--rover)';
    };
    calc.addEventListener('input', run); run();
  }

  /* ---------- radio timetable ---------- */
  const host = document.getElementById('tdma');
  if (!host) return;
  const NS = 'http://www.w3.org/2000/svg';
  const W = 760, LX = 64, RX = 744, H = 214, SPAN = 32;         // the first 32 ms of a ~171 ms cycle
  const tx = t => LX + (t / SPAN) * (RX - LX);
  const lanes = [['A0', 'beacon, then its reply'], ['Rover', 'poll'], ['A1', ''], ['A2', ''], ['A3', '']];
  const ly = i => 34 + i * 34;
  const svg = document.createElementNS(NS, 'svg');
  svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
  svg.setAttribute('role', 'img');
  svg.setAttribute('aria-label', 'Timeline of one ranging cycle: A0 beacon at 0 ms, the rover polls at 10 ms, the anchors reply 2, 7, 12 and 17 ms after the poll.');
  const el = (t, a, p = svg) => { const e = document.createElementNS(NS, t); for (const k in a) e.setAttribute(k, a[k]); p.appendChild(e); return e; };
  for (let t = 0; t <= SPAN; t += 2) {
    el('line', { x1: tx(t), x2: tx(t), y1: 20, y2: H - 26, class: 'axis', 'stroke-opacity': t % 10 ? .35 : .9 });
    if (t % 4 === 0) { const s = el('text', { x: tx(t), y: H - 10, 'text-anchor': 'middle', class: 'tick' }); s.textContent = t + ' ms'; }
  }
  lanes.forEach((l, i) => { const s = el('text', { x: 8, y: ly(i) + 5, class: 'lane-label' }); s.textContent = l[0]; });
  // frames: [lane, start ms, length ms, class, label]
  const frames = [[0, 0, 0.6, 'f-beacon', 'beacon'], [1, 10, 0.5, 'f-poll', 'poll'],
                  [0, 12, 0.5, 'f-resp', 'A0'], [2, 17, 0.5, 'f-resp', 'A1'], [3, 22, 0.5, 'f-resp', 'A2'], [4, 27, 0.5, 'f-resp', 'A3']];
  const shapes = frames.map(([lane, t0, len, cls, lab]) => {
    const r = el('rect', { x: tx(t0), y: ly(lane) - 9, width: Math.max(7, tx(t0 + len) - tx(t0)), height: 18, class: 'frame ' + cls, opacity: .25 });
    const s = el('text', { x: tx(t0) + 10, y: ly(lane) + 4, class: 'tick', style: 'fill:var(--ink)' }); s.textContent = lab;
    return { r, t0, len };
  });
  const guard = el('rect', { x: tx(0.6), y: ly(1) - 9, width: tx(10) - tx(0.6), height: 18, fill: 'var(--sunk)', opacity: .9 });
  svg.insertBefore(guard, shapes[0].r);
  const gl = el('text', { x: tx(5.3), y: ly(1) + 4, 'text-anchor': 'middle', class: 'tick' }); gl.textContent = 'guard 10 ms';
  const cursor = el('line', { x1: LX, x2: LX, y1: 18, y2: H - 26, class: 'cursor' });
  host.prepend(svg);

  const status = host.querySelector('.tdma-status'), btn = host.querySelector('.tdma-play'), miss = host.querySelector('[name=miss]');
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  let t = 0, playing = !reduce, last = performance.now();
  const notes = [[0, 'A0 sends the beacon. Everyone sets their clock to it.'],
                 [0.6, 'Guard time: the rover waits 10 ms so nobody is still transmitting.'],
                 [10, 'The rover broadcasts one poll and timestamps the moment it left.'],
                 [10.5, 'Each anchor timestamps the poll and waits for its own slot.'],
                 [12, 'A0 replies 2 ms after the poll, with its two timestamps.'],
                 [17, 'A1 replies after 7 ms.'], [22, 'A2 replies after 12 ms.'],
                 [27, 'A3 replies after 17 ms. Four distances from five frames.'],
                 [28, 'The rover solves its position. The rest of the ~171 ms cycle is free.']];
  function render() {
    const missed = miss && miss.checked;
    cursor.setAttribute('x1', tx(t)); cursor.setAttribute('x2', tx(t));
    shapes.forEach((s, i) => {
      const on = t >= s.t0;
      s.r.setAttribute('opacity', (i === 0 && missed) ? .08 : on ? 1 : .25);
    });
    let n = notes[0][1];
    for (const [tt, s] of notes) if (t >= tt) n = s;
    if (missed && t < 10) n = t < 0.6 ? 'The beacon is lost (A0 restarting, or interference).' : 'The rover keeps its own copy of A0’s period and polls on time anyway, for up to 10 s.';
    status.textContent = n;
  }
  function loop(now) {
    const dt = (now - last) / 1000; last = now;
    if (playing) { t += dt * 4; if (t > SPAN) t = 0; }       // slowed down 250 times
    render(); requestAnimationFrame(loop);
  }
  btn.addEventListener('click', () => { playing = !playing; btn.textContent = playing ? 'Pause' : 'Play'; });
  btn.textContent = playing ? 'Pause' : 'Play';
  svg.addEventListener('click', e => {
    const p = svg.createSVGPoint(); p.x = e.clientX; p.y = e.clientY;
    const q = p.matrixTransform(svg.getScreenCTM().inverse());
    t = Math.max(0, Math.min(SPAN, (q.x - LX) / (RX - LX) * SPAN)); render();
  });
  if (miss) miss.addEventListener('change', render);
  if (reduce) t = 28;
  render(); requestAnimationFrame(loop);
})();
