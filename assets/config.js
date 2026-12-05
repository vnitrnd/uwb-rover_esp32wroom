/* Settings generator: builds rover_config.h and the anchor lines from a form. Nothing leaves the browser. */
(function () {
  const form = document.getElementById('cfg');
  if (!form) return;
  const out = document.getElementById('cfg-out'), anchorOut = document.getElementById('anchor-out');
  const msg = document.getElementById('cfg-msg');
  const v = n => form.elements[n];
  const q = s => String(s).replace(/\\/g, '\\\\').replace(/"/g, '\\"');
  const num = (x, d) => { const f = parseFloat(x); return isFinite(f) ? f.toFixed(d) : null; };

  let touched = false;
  function build() {
    const errs = [];
    const ssid = v('ssid').value, pass = v('pass').value, host = v('host').value.trim() || 'uwb-rover';
    const ah = num(v('ah').value, 3), th = num(v('th').value, 3);
    if (!ssid) errs.push('Enter the Wi-Fi name.');
    if (ssid.length > 32) errs.push('A Wi-Fi name has at most 32 characters.');
    if (pass && (pass.length < 8 || pass.length > 63)) errs.push('A WPA2 password has 8 to 63 characters (leave it empty for an open network).');
    if (!/^[a-zA-Z0-9-]{1,32}$/.test(host)) errs.push('The rover name may contain only letters, digits and “-”.');
    if (ah === null || th === null || +ah <= 0 || +th < 0) errs.push('Enter both antenna heights in metres.');
    else if (+ah <= +th) errs.push('The anchors must hang higher than the tag.');
    const known = v('known').checked, sdeg = parseInt(v('sdeg').value || '0', 10);
    v('sdeg').disabled = !known;
    const tox = num(v('tox').value || 0, 2), toy = num(v('toy').value || 0, 2);
    msg.textContent = errs.join(' ');
    msg.hidden = !errs.length || !touched;

    const text =
`// ============================================================================================================
// rover_config.h - THE ONLY SETTINGS YOU NORMALLY EDIT (Wi-Fi, the rover's name, antenna heights)
// ============================================================================================================
#pragma once

// ---- Wi-Fi: the same network as anchor A0 and as the laptop / phone that opens the page
#define WIFI_SSID          "${q(ssid)}"
#define WIFI_PASS          "${q(pass)}"

// ---- the rover's name on the network: open  http://${host}.local  (no IP address needed)
//      letters, digits and '-' only. Change it if two rovers are on the same Wi-Fi.
#define ROVER_HOSTNAME     "${host}"

// ---- heights of the antennas above the floor (metres), used for the 3-D position
#define ANCHOR_HEIGHT_M    ${ah ?? '1.319'}
#define TAG_HEIGHT_M       ${th ?? '0.245'}

// ---- which way the rover faces when it is switched on
//   START_HEADING_KNOWN 0 (recommended): the rover may face ANY direction. It measures its heading itself:
//       * before its first trip it drives about 0.5 m STRAIGHT AHEAD and compares the gyro with the UWB track
//         (keep that space in front of it clear), or
//       * drive it straight by hand first (hold arrow up or down for about 2 s) - it learns the heading from that run.
//     After that, every straight leg keeps the heading accurate.
//   START_HEADING_KNOWN 1: it is always switched on facing START_HEADING_DEG (0 = towards A1): no measuring run.
#define START_HEADING_KNOWN        ${known ? 1 : 0}
#define START_HEADING_DEG          ${isFinite(sdeg) ? sdeg : 0}
// ---- keep the heading over an ESP32 restart (brownout / crash while running), so it need not be measured again
#define KEEP_HEADING_OVER_RESTART  ${v('keep').checked ? 1 : 0}

// ---- where the tag (UWB antenna) sits relative to the rover's turning centre, metres (forward, left). 0, 0 = above it
#define TAG_OFFSET_X_M     ${tox ?? '0.00'}
#define TAG_OFFSET_Y_M     ${toy ?? '0.00'}

// ---- anchor layout: 1 = anchor A0 measures and sends it (auto-calibration); 0 = typed in on the page
#define AUTO_ANCHORS        1
// ---- 1 = ask A0 to measure the anchors again after every rover start (the page shows "Auto-calibration in Process")
#define CALIBRATE_ON_START  ${v('calib').checked ? 1 : 0}
// ---- if A0 is not heard within this many seconds, the last saved layout is used
#define CALIB_WAIT_A0_S     30

// ---- session log kept in the WROVER's PSRAM (download it from the page: Display -> Download the session log)
#define LOG_BUFFER_KB       1024
`;
    out.textContent = text;
    const which = form.querySelector('input[name=anchor]:checked').value;
    anchorOut.textContent =
`// anchor_p2p_calibration.ino, board ${which}
#define WIFI_SSID          "${q(ssid)}"      // used by A0 only; harmless on A1..A3
#define WIFI_PASS          "${q(pass)}"
#define ANCHOR_ID           0x${which}`;
    document.getElementById('cfg-url').textContent = `http://${host}.local`;
    return !errs.length;
  }
  form.addEventListener('input', e => { if (e.target.name === 'ssid' || e.target.name === 'pass' || e.target.name === 'host' || e.target.name === 'ah' || e.target.name === 'th') touched = true; build(); });
  form.addEventListener('change', build);
  document.getElementById('cfg-dl').addEventListener('click', () => {
    touched = true;
    if (!build()) { msg.focus(); return; }
    const blob = new Blob([out.textContent], { type: 'text/plain' });
    const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = 'rover_config.h';
    document.body.appendChild(a); a.click(); setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 500);
  });
  build();
})();
