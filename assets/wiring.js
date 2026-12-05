/* Connection explorer: show only the wires that touch the chosen part. */
(function () {
  const box = document.getElementById('explorer');
  if (!box) return;
  const chips = [...box.querySelectorAll('.chip')], rows = [...box.querySelectorAll('tbody tr')], count = box.querySelector('.count-out');
  function show(part) {
    chips.forEach(c => c.setAttribute('aria-pressed', c.dataset.part === part));
    let n = 0;
    rows.forEach(r => {
      const hit = part === 'all' || r.dataset.parts.split(' ').includes(part);
      r.hidden = !hit; if (hit) n++;
    });
    const name = chips.find(c => c.dataset.part === part).textContent;
    count.textContent = part === 'all' ? `All ${n} connections` : `${n} connection${n === 1 ? '' : 's'} to ${name}`;
  }
  chips.forEach(c => c.addEventListener('click', () => show(c.dataset.part)));
  show('all');
})();
