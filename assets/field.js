/* Home page: a plan of the anchor area. Click anywhere and a simulated rover follows the same logic as the real one:
   measure, turn on the spot, drive straight, slow down, stop inside the 20 cm circle. */
(function () {
  const host = document.getElementById('field');
  if (!host) return;
  const NS = 'http://www.w3.org/2000/svg';
  const A = [{ n: 'A0', x: 0, y: 0 }, { n: 'A1', x: 5.8, y: 0 }, { n: 'A2', x: 5.75, y: 2.7 }, { n: 'A3', x: 0.05, y: 2.75 }];
  const DZ = 1.319 - 0.245;                     // anchors hang higher than the tag
  const X0 = -0.9, X1 = 6.7, Y0 = -0.75, Y1 = 3.5, S = 100;   // metres -> px
  const W = (X1 - X0) * S, H = (Y1 - Y0) * S;
  const px = x => (x - X0) * S, py = y => (Y1 - y) * S;
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;

  const svg = document.createElementNS(NS, 'svg');
  svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
  svg.setAttribute('role', 'img');
  svg.setAttribute('tabindex', '0');
  svg.setAttribute('aria-label', 'Plan of the anchor area. Click or tap a point and the simulated rover drives there. Press Enter to pick a random target.');
  const el = (tag, attrs, parent = svg) => { const e = document.createElementNS(NS, tag); for (const k in attrs) e.setAttribute(k, attrs[k]); parent.appendChild(e); return e; };

  // grid
  const g = el('g', {});
  for (let x = Math.ceil(X0 * 2) / 2; x <= X1; x += 0.5) el('line', { x1: px(x), x2: px(x), y1: 0, y2: H, class: Number.isInteger(x) ? 'grid-major' : 'grid-minor' }, g);
  for (let y = Math.ceil(Y0 * 2) / 2; y <= Y1; y += 0.5) el('line', { y1: py(y), y2: py(y), x1: 0, x2: W, class: Number.isInteger(y) ? 'grid-major' : 'grid-minor' }, g);
  const sc = el('g', {});
  el('line', { x1: px(5.5), x2: px(6.5), y1: py(-0.5), y2: py(-0.5), stroke: 'currentColor', 'stroke-width': 2, style: 'color:var(--graphite)' }, sc);
  const st = el('text', { x: px(6), y: py(-0.5) - 6, 'text-anchor': 'middle', class: 'anchor-label', style: 'font-weight:500;font-size:11px;fill:var(--graphite)' }, sc); st.textContent = '1 m';

  el('polygon', { points: A.map(a => `${px(a.x)},${py(a.y)}`).join(' '), class: 'area' });
  const rings = A.map(() => el('circle', { class: 'ring', r: 0 }));
  const rays = A.map(() => el('line', { class: 'ray' }));
  const trail = el('polyline', { class: 'trail', points: '' });
  const tRing = el('circle', { class: 'target-ring', r: 0.2 * S, visibility: 'hidden' });
  const tDot = el('circle', { class: 'target-dot', r: 3.5, visibility: 'hidden' });
  const pulse = el('circle', { class: 'pulse', r: 0, opacity: 0 });
  const labels = A.map(() => el('text', { class: 'dist-label', 'text-anchor': 'middle' }));
  A.forEach(a => {
    el('rect', { x: px(a.x) - 7, y: py(a.y) - 7, width: 14, height: 14, rx: 3, class: 'anchor-body', transform: `rotate(45 ${px(a.x)} ${py(a.y)})` });
    const t = el('text', { x: px(a.x) + (a.x > 3 ? 14 : -14), y: py(a.y) + (a.y > 1 ? -10 : 22), 'text-anchor': a.x > 3 ? 'start' : 'end', class: 'anchor-label' });
    t.textContent = a.n;
  });
  const rover = el('g', {});
  el('rect', { x: -17, y: -12, width: 34, height: 24, rx: 4, class: 'rover-body' }, rover);
  el('path', { d: 'M8 -6 L16 0 L8 6 Z', class: 'rover-nose' }, rover);
  host.prepend(svg);

  // readout
  const R = id => host.querySelector(`[data-r="${id}"]`);
  const hint = host.querySelector('.field-hint');

  // state
  const r = { x: 1.2, y: 0.9, th: 20 * Math.PI / 180, v: 0 };
  let target = null, state = 'Waiting for a target', phase = 'idle', phaseT = 0, tripT = 0, trailPts = [], lastRange = 0, stopErr = 0;
  const norm = a => Math.atan2(Math.sin(a), Math.cos(a));

  function setTarget(x, y, auto) {
    x = Math.min(X1 - 0.25, Math.max(X0 + 0.25, x)); y = Math.min(Y1 - 0.25, Math.max(Y0 + 0.25, y));
    target = { x, y }; phase = 'measure'; phaseT = 0; tripT = 0; trailPts = [[r.x, r.y]];
    stopErr = 0.02 + Math.random() * 0.07;          // the real rover ends a few cm off the exact point
    tRing.setAttribute('cx', px(x)); tRing.setAttribute('cy', py(y)); tDot.setAttribute('cx', px(x)); tDot.setAttribute('cy', py(y));
    tRing.setAttribute('visibility', 'visible'); tDot.setAttribute('visibility', 'visible');
    if (hint && !auto) hint.style.opacity = 0;
    if (reduce) { r.th = Math.atan2(y - r.y, x - r.x); const d = Math.hypot(x - r.x, y - r.y); r.x += (x - r.x) * (1 - stopErr / Math.max(d, .01)); r.y += (y - r.y) * (1 - stopErr / Math.max(d, .01)); phase = 'done'; tripT = 0; draw(); }
  }
  function svgPoint(evt) {
    const p = svg.createSVGPoint(); p.x = evt.clientX; p.y = evt.clientY;
    const q = p.matrixTransform(svg.getScreenCTM().inverse());
    return { x: q.x / S + X0, y: Y1 - q.y / S };
  }
  svg.addEventListener('click', e => { const p = svgPoint(e); setTarget(p.x, p.y); });
  svg.addEventListener('keydown', e => {
    if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); setTarget(0.4 + Math.random() * 5, 0.3 + Math.random() * 2.2); }
  });
  const rnd = host.querySelector('[data-action="random"]');
  if (rnd) rnd.addEventListener('click', () => setTarget(0.4 + Math.random() * 5, 0.3 + Math.random() * 2.2));

  function step(dt) {
    if (!target || phase === 'idle' || phase === 'done') return;
    tripT += dt; phaseT += dt;
    const dx = target.x - r.x, dy = target.y - r.y, dist = Math.hypot(dx, dy), brg = Math.atan2(dy, dx);
    if (phase === 'measure') {
      state = 'Measuring position';
      if (phaseT > 0.6) { phase = dist < 0.2 ? 'done' : 'turn'; phaseT = 0; }
    } else if (phase === 'turn') {
      state = 'Turning to face the target';
      const err = norm(brg - r.th), deg = Math.abs(err) * 180 / Math.PI;
      const rate = Math.min(75, Math.max(20, 2 * deg)) * Math.PI / 180;
      const d = Math.sign(err) * Math.min(Math.abs(err), rate * dt);
      r.th = norm(r.th + d);
      if (deg < 1.5) { phase = 'drive'; phaseT = 0; }
    } else if (phase === 'drive') {
      const vmax = dist > 1.5 ? 0.55 : 0.3;
      state = dist > 1.5 ? 'Driving straight' : 'Slowing down near the target';
      r.v += Math.sign(vmax - r.v) * Math.min(Math.abs(vmax - r.v), 0.9 * dt);
      const corr = norm(brg - r.th);                       // gentle cross-track correction
      r.th = norm(r.th + Math.max(-0.17, Math.min(0.17, corr)) * dt);
      const adv = Math.min(r.v * dt, Math.max(0, dist - stopErr));
      r.x += Math.cos(r.th) * adv; r.y += Math.sin(r.th) * adv;
      if (dist - stopErr <= 0.004) { r.v = 0; phase = 'settle'; phaseT = 0; }
      if (trailPts.length === 0 || Math.hypot(trailPts[trailPts.length - 1][0] - r.x, trailPts[trailPts.length - 1][1] - r.y) > 0.04) trailPts.push([r.x, r.y]);
    } else if (phase === 'settle') {
      state = 'Stopped, checking the position';
      if (phaseT > 0.8) { phase = 'done'; }
    }
    if (phase === 'done') state = `Arrived, ${Math.round(Math.hypot(target.x - r.x, target.y - r.y) * 100)} cm from the target`;
  }

  function draw() {
    const rx = px(r.x), ry = py(r.y);
    A.forEach((a, i) => {
      const h = Math.hypot(r.x - a.x, r.y - a.y), slant = Math.hypot(h, DZ);
      rings[i].setAttribute('cx', px(a.x)); rings[i].setAttribute('cy', py(a.y)); rings[i].setAttribute('r', h * S);
      rays[i].setAttribute('x1', px(a.x)); rays[i].setAttribute('y1', py(a.y)); rays[i].setAttribute('x2', rx); rays[i].setAttribute('y2', ry);
      labels[i].setAttribute('x', (px(a.x) + rx) / 2); labels[i].setAttribute('y', (py(a.y) + ry) / 2 - 4);
      labels[i].textContent = slant.toFixed(2) + ' m';
      const cell = R('a' + i); if (cell) cell.textContent = slant.toFixed(2) + ' m';
    });
    rover.setAttribute('transform', `translate(${rx} ${ry}) rotate(${-r.th * 180 / Math.PI})`);
    trail.setAttribute('points', trailPts.map(p => `${px(p[0])},${py(p[1])}`).join(' '));
    R('pos').textContent = `${r.x.toFixed(2)}, ${r.y.toFixed(2)} m`;
    R('hdg').textContent = `${Math.round(((r.th * 180 / Math.PI) + 360) % 360)}°`;
    R('dist').textContent = target ? `${(Math.hypot(target.x - r.x, target.y - r.y) * 100).toFixed(0)} cm` : '–';
    R('time').textContent = target ? `${tripT.toFixed(1)} s` : '–';
    R('state').textContent = state;
  }

  let last = performance.now();
  function loop(now) {
    const dt = Math.min(0.05, (now - last) / 1000); last = now;
    step(dt);
    // one ranging pulse from the rover every cycle (~171 ms) while a trip runs
    if (!reduce && target && phase !== 'done') {
      lastRange += dt;
      const k = lastRange / 0.171;
      if (k >= 1) lastRange = 0;
      pulse.setAttribute('cx', px(r.x)); pulse.setAttribute('cy', py(r.y));
      pulse.setAttribute('r', 8 + k * 40); pulse.setAttribute('opacity', (1 - k) * 0.6);
    } else pulse.setAttribute('opacity', 0);
    draw();
    requestAnimationFrame(loop);
  }
  draw();
  requestAnimationFrame(loop);
  // one demonstration trip when the page opens
  if (!reduce) setTimeout(() => { if (!target) setTarget(4.3, 1.9, true); }, 900);
})();
