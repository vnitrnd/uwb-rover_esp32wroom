/* UWB Rover docs: theme, menu, search, contents highlight, copy buttons, lightbox, checklists, FAQ filter */
(function () {
  const $ = (s, r = document) => r.querySelector(s), $$ = (s, r = document) => [...r.querySelectorAll(s)];
  const store = {
    get(k) { try { return localStorage.getItem(k); } catch (e) { return null; } },
    set(k, v) { try { localStorage.setItem(k, v); } catch (e) {} },
    del(k) { try { localStorage.removeItem(k); } catch (e) {} }
  };

  /* theme */
  const themeBtn = $('.theme-btn');
  if (themeBtn) themeBtn.addEventListener('click', () => {
    const root = document.documentElement;
    const dark = root.getAttribute('data-theme') ? root.getAttribute('data-theme') === 'dark'
      : matchMedia('(prefers-color-scheme: dark)').matches;
    const next = dark ? 'light' : 'dark';
    root.setAttribute('data-theme', next); store.set('uwb-theme', next);
    document.dispatchEvent(new CustomEvent('themechange'));
  });

  /* mobile menu */
  const menuBtn = $('.menu-btn');
  if (menuBtn) {
    menuBtn.addEventListener('click', () => {
      const open = document.body.classList.toggle('nav-open');
      menuBtn.setAttribute('aria-expanded', open);
    });
    document.addEventListener('click', e => {
      if (document.body.classList.contains('nav-open') && !e.target.closest('.sidebar') && !e.target.closest('.menu-btn')) {
        document.body.classList.remove('nav-open'); menuBtn.setAttribute('aria-expanded', 'false');
      }
    });
  }

  /* search */
  const dlg = $('.search-dialog'), input = dlg && $('input', dlg), list = dlg && $('.search-results', dlg);
  let sel = -1;
  const esc = s => s.replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  function openSearch() { if (!dlg) return; dlg.showModal(); input.value = ''; render(''); input.focus(); }
  function render(q) {
    const idx = window.SEARCH_INDEX || [];
    q = q.trim().toLowerCase();
    if (!q) { list.innerHTML = '<li class="search-empty">Type a word, for example <b>BMS</b>, <b>calibration</b> or <b>gyro</b>.</li>'; sel = -1; return; }
    const words = q.split(/\s+/).filter(Boolean);
    const hits = [];
    for (const s of idx) {
      const h = s.h.toLowerCase(), x = s.x.toLowerCase();
      let score = 0, ok = true;
      for (const w of words) {
        const inH = h.includes(w), inX = x.includes(w);
        if (!inH && !inX) { ok = false; break; }
        score += (inH ? 10 : 0) + (inX ? 2 : 0) + (h.startsWith(w) ? 4 : 0);
      }
      if (ok) hits.push([score, s]);
    }
    hits.sort((a, b) => b[0] - a[0]);
    if (!hits.length) { list.innerHTML = `<li class="search-empty">Nothing matches “${esc(q)}”. Try a shorter word, or open the <a href="faq.html">FAQ</a>.</li>`; sel = -1; return; }
    const mark = t => { let r = esc(t); for (const w of words) r = r.replace(new RegExp('(' + w.replace(/[.*+?^${}()|[\]\\]/g, '\\$&') + ')', 'ig'), '<mark>$1</mark>'); return r; };
    list.innerHTML = hits.slice(0, 12).map(([, s]) => {
      const x = s.x, i = x.toLowerCase().indexOf(words[0]);
      const snip = (i > 40 ? '…' : '') + x.slice(Math.max(0, i - 40), i + 110) + '…';
      const href = (s.p === 'index' ? 'index' : s.p) + '.html' + (s.id ? '#' + s.id : '');
      return `<li><a href="${href}"><span class="where">${esc(s.t)}</span><br>${mark(s.h)}<div class="snip">${mark(snip)}</div></a></li>`;
    }).join('');
    sel = -1;
  }
  if (dlg) {
    $$('.search-trigger').forEach(b => b.addEventListener('click', openSearch));
    input.addEventListener('input', () => render(input.value));
    input.addEventListener('keydown', e => {
      const items = $$('a', list);
      if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
        e.preventDefault(); if (!items.length) return;
        sel = (sel + (e.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length;
        items.forEach((a, i) => a.classList.toggle('sel', i === sel)); items[sel].scrollIntoView({ block: 'nearest' });
      } else if (e.key === 'Enter') {
        const a = items[sel >= 0 ? sel : 0]; if (a) { location.href = a.href; dlg.close(); }
      }
    });
    dlg.addEventListener('click', e => { if (e.target === dlg) dlg.close(); });
    list.addEventListener('click', e => { if (e.target.closest('a')) dlg.close(); });
    document.addEventListener('keydown', e => {
      const typing = /INPUT|TEXTAREA|SELECT/.test(document.activeElement.tagName);
      if ((e.key === '/' && !typing) || ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'k')) { e.preventDefault(); openSearch(); }
    });
  }

  /* on-this-page highlight */
  const tocLinks = $$('.toc a');
  if (tocLinks.length && 'IntersectionObserver' in window) {
    const map = new Map(tocLinks.map(a => [a.getAttribute('href').slice(1), a]));
    const heads = [...map.keys()].map(id => document.getElementById(id)).filter(Boolean);
    const visible = new Set();
    const obs = new IntersectionObserver(es => {
      es.forEach(e => e.isIntersecting ? visible.add(e.target.id) : visible.delete(e.target.id));
      let current = null;
      for (const h of heads) { if (visible.has(h.id)) { current = h.id; break; } }
      if (!current) { const y = window.scrollY + 120; for (const h of heads) if (h.offsetTop <= y) current = h.id; }
      tocLinks.forEach(a => a.classList.toggle('active', a.getAttribute('href') === '#' + current));
    }, { rootMargin: '-70px 0px -65% 0px' });
    heads.forEach(h => obs.observe(h));
  }

  /* copy buttons */
  $$('pre').forEach(pre => {
    if (pre.dataset.nocopy !== undefined) return;
    const b = document.createElement('button'); b.className = 'copy-btn'; b.type = 'button'; b.textContent = 'Copy';
    b.addEventListener('click', async () => {
      const text = pre.querySelector('code') ? pre.querySelector('code').innerText : pre.innerText.replace(/Copy$/, '');
      try { await navigator.clipboard.writeText(text); b.textContent = 'Copied'; } catch (e) { b.textContent = 'Select and copy'; }
      setTimeout(() => (b.textContent = 'Copy'), 1600);
    });
    pre.appendChild(b);
  });

  /* lightbox */
  const zoomables = $$('img.zoomable');
  if (zoomables.length) {
    const lb = document.createElement('dialog'); lb.className = 'lightbox';
    lb.innerHTML = '<button type="button">Close</button><img alt="">';
    document.body.appendChild(lb);
    const img = $('img', lb);
    zoomables.forEach(z => {
      z.tabIndex = 0; z.setAttribute('role', 'button');
      const open = () => { img.src = z.dataset.full || z.src; img.alt = z.alt; lb.showModal(); };
      z.addEventListener('click', open);
      z.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); open(); } });
    });
    lb.addEventListener('click', () => lb.close());
  }

  /* checklists that remember ticks */
  $$('[data-checklist]').forEach(box => {
    const key = 'uwb-check-' + box.dataset.checklist;
    let saved = {}; try { saved = JSON.parse(store.get(key) || '{}'); } catch (e) {}
    const inputs = $$('input[type=checkbox]', box), bar = $('.progress', box);
    inputs.forEach((c, i) => { c.checked = !!saved[i]; c.addEventListener('change', update); });
    const reset = $('.reset', box);
    if (reset) reset.addEventListener('click', () => { inputs.forEach(c => (c.checked = false)); update(); });
    function update() {
      const s = {}; inputs.forEach((c, i) => { if (c.checked) s[i] = 1; });
      store.set(key, JSON.stringify(s));
      const done = Object.keys(s).length;
      if (bar) { $('i', bar).style.width = (100 * done / inputs.length) + '%'; $('.count', bar).textContent = `${done} of ${inputs.length} done`; }
    }
    update();
  });

  /* FAQ filter */
  const faqInput = $('#faq-filter');
  if (faqInput) {
    const items = $$('details.qa'), groups = $$('.faq-group'), countEl = $('#faq-count');
    const run = () => {
      const q = faqInput.value.trim().toLowerCase(); let n = 0;
      items.forEach(d => { const hit = !q || d.textContent.toLowerCase().includes(q); d.hidden = !hit; if (hit) n++; if (q && hit) d.open = true; if (!q) d.open = false; });
      groups.forEach(g => (g.hidden = !$$('details.qa', g).some(d => !d.hidden)));
      countEl.textContent = q ? `${n} matching question${n === 1 ? '' : 's'}` : `${items.length} questions`;
    };
    faqInput.addEventListener('input', run); run();
    if (location.hash) { const d = document.getElementById(location.hash.slice(1)); if (d && d.tagName === 'DETAILS') d.open = true; }
  }
})();
