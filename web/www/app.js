// robo-control playground: drives the WebAssembly simulators and draws them.
//
// Every sandbox exists twice in the module (slot 0 = A, slot 1 = B). In
// compare mode both slots receive exactly the same inputs each frame and only
// the controller differs, so the two robots can be compared side by side.
'use strict';

const W = 960, H = 560;
const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');
const hintEl = document.getElementById('hint');
const C = {
  ink: '#1d2433', muted: '#8a93a3', line: '#e2e0d9', grid: '#efede7',
  accent: '#2f6fde', orange: '#f08c00', red: '#e03131', green: '#2f9e44', purple: '#7048e8',
};
// Slot colours: A blue, B magenta.
const SLOT = [
  { main: '#2f6fde', soft: 'rgba(47,111,222,0.45)', pred: '#7048e8', name: 'A' },
  { main: '#d6336c', soft: 'rgba(214,51,108,0.45)', pred: '#e8590c', name: 'B' },
];

let wasm = null, ioPtr = 0;
const io = () => new Float64Array(wasm.memory.buffer, ioPtr, 8192);
// Each step overwrites the shared buffer, so take a copy per slot.
const snap = (n = 160) => io().slice(0, n);

const state = {
  tab: 'cartpole', paused: false, speed: 1, compare: false,
  cp: { mode: [0, 1], push: 0, ptr: 0, keys: { l: false, r: false }, hist: [[], []] },
  dr: { mode: [0, 2], wind: 0, trail: [[], []], drag: false },
  arm: { mode: [2, 0], payload: 0, trail: [[], []] },
  amr: { mode: [0, 3], vmax: 1.2, drawing: null, line: [], lastPts: null, trail: [[], []] },
};
const slots = () => (state.compare ? [0, 1] : [0]);

// ------------------------------------------------------------------ helpers
function fitCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth || W;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(w * H / W * dpr);
  ctx.setTransform(canvas.width / W, 0, 0, canvas.height / H, 0, 0);
}
function toLogical(ev) {
  const r = canvas.getBoundingClientRect();
  return { x: (ev.clientX - r.left) * W / r.width, y: (ev.clientY - r.top) * H / r.height };
}
function seg(id, onPick) {
  const el = document.getElementById(id);
  el.addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    el.querySelectorAll('button').forEach((x) => x.classList.toggle('on', x === b));
    onPick(Number(b.dataset.v));
  });
}
function segLabel(id, v) {
  const b = document.querySelector(`#${id} button[data-v="${v}"]`);
  return b ? b.textContent.trim() : '';
}
function slider(id, fmt, onChange) {
  const el = document.getElementById(id), out = document.getElementById(id + '-v');
  const upd = () => { const v = Number(el.value); out.textContent = fmt(v); onChange(v); };
  el.addEventListener('input', upd);
  upd();
}
function line(pts, color, width, dash) {
  if (pts.length < 2) return;
  ctx.save();
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  if (dash) ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(pts[0][0], pts[0][1]);
  for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
  ctx.stroke();
  ctx.restore();
}
function dot(x, y, r, fill, stroke) {
  ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2);
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 2; ctx.stroke(); }
}
function arrow(x0, y0, x1, y1, color, width = 3) {
  const a = Math.atan2(y1 - y0, x1 - x0), len = Math.hypot(x1 - x0, y1 - y0);
  if (len < 2) return;
  const h = Math.min(10, len * 0.5);
  ctx.save();
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width; ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1 - h * 0.6 * Math.cos(a), y1 - h * 0.6 * Math.sin(a)); ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - h * Math.cos(a - 0.45), y1 - h * Math.sin(a - 0.45));
  ctx.lineTo(x1 - h * Math.cos(a + 0.45), y1 - h * Math.sin(a + 0.45));
  ctx.closePath(); ctx.fill();
  ctx.restore();
}
function text(s, x, y, color = C.ink, size = 13, align = 'left', weight = 400) {
  ctx.fillStyle = color; ctx.font = `${weight} ${size}px system-ui, sans-serif`; ctx.textAlign = align; ctx.fillText(s, x, y);
}
function tag(slot, x, y) {
  // Small "A" / "B" badge.
  ctx.fillStyle = SLOT[slot].main;
  ctx.beginPath(); ctx.roundRect(x - 9, y - 9, 18, 18, 4); ctx.fill();
  text(SLOT[slot].name, x, y + 4.5, '#fff', 12, 'center', 700);
}
function clear() { ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, W, H); }
function grid(sx, sy, step, x0, y0, x1, y1) {
  ctx.save(); ctx.strokeStyle = C.grid; ctx.lineWidth = 1;
  for (let x = x0; x <= x1 + 1e-9; x += step) { const p = sx(x); ctx.beginPath(); ctx.moveTo(p, sy(y0)); ctx.lineTo(p, sy(y1)); ctx.stroke(); }
  for (let y = y0; y <= y1 + 1e-9; y += step) { const p = sy(y); ctx.beginPath(); ctx.moveTo(sx(x0), p); ctx.lineTo(sx(x1), p); ctx.stroke(); }
  ctx.restore();
}
function stripChart(x, y, w, h, series, lo, hi, label) {
  ctx.save();
  ctx.fillStyle = 'rgba(246,245,241,0.9)'; ctx.fillRect(x, y, w, h);
  ctx.strokeStyle = C.line; ctx.strokeRect(x + 0.5, y + 0.5, w, h);
  const yy = (v) => y + h - (Math.min(hi, Math.max(lo, v)) - lo) / (hi - lo) * h;
  if (lo < 0 && hi > 0) line([[x, yy(0)], [x + w, yy(0)]], C.line, 1);
  for (const s of series) {
    const n = s.data.length;
    line(s.data.map((v, i) => [x + w * i / Math.max(1, n - 1), yy(v)]), s.color, 1.6);
  }
  text(label, x + 6, y + 14, C.muted, 11);
  ctx.restore();
}
function push(arr, v, max) { arr.push(v); if (arr.length > max) arr.shift(); }

// Stats panel. Single mode: label/value list. Compare mode: A vs B table where
// each metric names which direction is better and the winner gets a star.
const fmtNum = (v, digits, unit) => (Number.isFinite(v) ? `${v.toFixed(digits)} ${unit}`.trim() : '—');
function renderStats(id, metrics, ds, modeIds) {
  const el = document.getElementById(id);
  if (!state.compare) {
    el.innerHTML = '<dl>' + metrics.map((m) => `<dt>${m.label}</dt><dd>${m.fmt(m.get(ds[0]))}</dd>`).join('') + '</dl>';
    return;
  }
  const head = `<tr><th></th><th class="a">A ${segLabel(modeIds[0], state[modeIds[2]].mode[0])}</th><th class="b">B ${segLabel(modeIds[1], state[modeIds[2]].mode[1])}</th></tr>`;
  const rows = metrics.map((m) => {
    const va = m.get(ds[0]), vb = m.get(ds[1]);
    let win = -1;
    if (m.better) {
      // A missing value (NaN: not reached yet) never wins.
      const sa = Number.isFinite(va) ? va : (m.better === 'low' ? Infinity : -Infinity);
      const sb = Number.isFinite(vb) ? vb : (m.better === 'low' ? Infinity : -Infinity);
      if (Number.isFinite(sa) || Number.isFinite(sb)) {
        const rel = Math.abs(sa - sb) / Math.max(1e-9, Math.abs(sa), Math.abs(sb));
        if (!Number.isFinite(sa - sb) || rel > 0.02) win = (m.better === 'low' ? sa < sb : sa > sb) ? 0 : 1;
      }
    }
    return `<tr><td>${m.label}</td><td class="${win === 0 ? 'win' : ''}">${m.fmt(va)}</td><td class="${win === 1 ? 'win' : ''}">${m.fmt(vb)}</td></tr>`;
  });
  el.innerHTML = `<table>${head}${rows.join('')}</table>`;
}

// ------------------------------------------------------------------ cart-pole
const CP = { s: 180, track: 2.4 };
const CP_METRICS = [
  { label: '倒立までの時間', get: (d) => d[10], fmt: (v) => fmtNum(v, 2, 's'), better: 'low' },
  { label: '平均の力 (RMS)', get: (d) => d[11], fmt: (v) => fmtNum(v, 1, 'N'), better: 'low' },
  { label: '倒立継続', get: (d) => d[7], fmt: (v) => fmtNum(v, 1, 's'), better: 'high' },
  { label: '角度 θ', get: (d) => d[2] * 180 / Math.PI, fmt: (v) => fmtNum(v, 1, '°') },
  { label: '台車位置 p', get: (d) => d[0], fmt: (v) => fmtNum(v, 2, 'm') },
  { label: '入力 u', get: (d) => d[4], fmt: (v) => fmtNum(v, 1, 'N') },
  { label: '時刻 t', get: (d) => d[6], fmt: (v) => fmtNum(v, 1, 's') },
];
function cpDraw(d, slot, cy, poleScale) {
  const [p, , th, , u, bal, , , l] = d;
  const sx = (x) => W / 2 + x * CP.s;
  ctx.fillStyle = '#f1efe9'; ctx.fillRect(sx(-CP.track) - 20, cy + 22, (2 * CP.track) * CP.s + 40, 10);
  for (const e of [-1, 1]) { ctx.fillStyle = C.ink; ctx.fillRect(sx(e * CP.track) + (e > 0 ? 14 : -20), cy - 10, 6, 42); }
  for (let x = -2; x <= 2; x++) { line([[sx(x), cy + 32], [sx(x), cy + 40]], C.muted, 1); text(`${x} m`, sx(x), cy + 54, C.muted, 11, 'center'); }
  const cx = sx(p);
  ctx.fillStyle = state.compare ? SLOT[slot].main : (bal ? C.accent : C.ink);
  ctx.globalAlpha = bal || !state.compare ? 1 : 0.75;
  ctx.beginPath(); ctx.roundRect(cx - 44, cy - 16, 88, 32, 6); ctx.fill();
  ctx.globalAlpha = 1;
  dot(cx - 26, cy + 18, 7, '#444'); dot(cx + 26, cy + 18, 7, '#444');
  // pole: theta = 0 upright, positive leans towards +x; drawn longer than l for visibility
  const L = l * CP.s * poleScale;
  const bx = cx + L * Math.sin(th), by = cy - L * Math.cos(th);
  line([[cx, cy], [bx, by]], C.ink, 6);
  dot(bx, by, 13, C.orange, C.ink);
  dot(cx, cy, 5, '#fff', C.ink);
  if (Math.abs(u) > 0.2) arrow(cx, cy, cx + u * 4, cy, '#1c7ed6', 4);
  if (Math.abs(state.cp.push) > 0.1) arrow(cx - Math.sign(state.cp.push) * 120, cy - 40, cx - Math.sign(state.cp.push) * 50, cy - 40, C.red, 5);
  if (state.compare) { tag(slot, 26, cy - 4); text(segLabel(slot ? 'cp-mode-b' : 'cp-mode', state.cp.mode[slot]), 42, cy + 1, SLOT[slot].main, 13, 'left', 600); }
}
function cpView(ds) {
  const st = state.cp;
  clear();
  if (!state.compare) {
    const d = ds[0];
    push(st.hist[0], [d[2], d[4]], 300);
    cpDraw(d, 0, 330, 2.2);
    stripChart(16, 400, 440, 140, [{ data: st.hist[0].map((h) => h[0]), color: C.orange }], -Math.PI, Math.PI, 'θ [rad]  (0 = 倒立)');
    stripChart(W - 456, 400, 440, 140, [{ data: st.hist[0].map((h) => h[1]), color: C.accent }], -22, 22, 'u [N]  (actuator)');
    if (d[7] > 2) text(`倒立 ${d[7].toFixed(1)} s 継続中 🎉`, W / 2, 40, C.green, 18, 'center');
    return;
  }
  ds.forEach((d, s) => push(st.hist[s], [d[2], d[4]], 300));
  // Two tracks; a hanging pole (1.2x drawn length) still clears the track and chart below it.
  cpDraw(ds[0], 0, 175, 1.2);
  cpDraw(ds[1], 1, 335, 1.2);
  stripChart(16, 452, W - 32, 98, ds.map((_, s) => ({ data: st.hist[s].map((h) => h[0]), color: SLOT[s].main })), -Math.PI, Math.PI, 'θ [rad]  A / B  (0 = 倒立)');
}

// ------------------------------------------------------------------ drone
const DR = { s: 80, w: 12, h: 7 };
const drX = (x) => x * DR.s, drY = (z) => H - z * DR.s;
const drInv = (p) => [p.x / DR.s, (H - p.y) / DR.s];
const windParticles = Array.from({ length: 70 }, () => [Math.random() * W, Math.random() * (H - 40)]);
const DR_METRICS = [
  { label: 'RMS 追従誤差', get: (d) => d[15], fmt: (v) => fmtNum(v * 100, 1, 'cm'), better: 'low' },
  { label: '最大追従誤差', get: (d) => d[16], fmt: (v) => fmtNum(v * 100, 1, 'cm'), better: 'low' },
  { label: '推力の積分', get: (d) => d[17], fmt: (v) => fmtNum(v, 0, 'N·s'), better: 'low' },
  { label: '墜落', get: (d) => d[13], fmt: (v) => (v ? '💥 墜落' : 'なし'), better: 'low' },
  { label: '目標までの距離', get: (d) => Math.hypot(d[0] - d[10], d[1] - d[11]), fmt: (v) => fmtNum(v, 2, 'm') },
  { label: '姿勢 θ', get: (d) => d[2] * 180 / Math.PI, fmt: (v) => fmtNum(v, 1, '°') },
  { label: '時刻 t', get: (d) => d[12], fmt: (v) => fmtNum(v, 1, 's') },
];
function drDrawBody(d, slot) {
  const [x, z, th, , , , fl, fr] = d;
  const crashed = d[13];
  const bx = drX(x), bz = drY(z), half = 34;
  ctx.save(); ctx.translate(bx, bz); ctx.rotate(-th); // theta > 0 tilts thrust to -x
  ctx.fillStyle = crashed ? C.red : (state.compare ? SLOT[slot].main : C.ink);
  ctx.beginPath(); ctx.roundRect(-half, -4, 2 * half, 8, 3); ctx.fill();
  ctx.beginPath(); ctx.roundRect(-10, -9, 20, 12, 4); ctx.fill();
  for (const [sgn, f] of [[-1, fl], [1, fr]]) {
    ctx.fillStyle = '#9aa3b2'; ctx.fillRect(sgn * half - 14, -12, 28, 3);
    arrow(sgn * half, -14, sgn * half, -14 - f * 5, state.compare ? SLOT[slot].soft : C.accent, 3);
  }
  ctx.restore();
  if (state.compare) tag(slot, bx, bz + 22);
}
function drView(ds) {
  const st = state.dr;
  const d0 = ds[0];
  clear();
  grid(drX, drY, 1, 0, 0, DR.w, DR.h);
  const wtot = st.wind + d0[14];
  ctx.save(); ctx.strokeStyle = 'rgba(47,111,222,0.25)'; ctx.lineWidth = 1.5;
  for (const p of windParticles) {
    p[0] += wtot * 1.6; if (p[0] > W) p[0] -= W; if (p[0] < 0) p[0] += W;
    if (Math.abs(wtot) > 0.15) { ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(p[0] - wtot * 6, p[1]); ctx.stroke(); }
  }
  ctx.restore();
  ctx.fillStyle = '#e9e5da'; ctx.fillRect(0, drY(0) - 4, W, 8);
  // target (shared)
  const Tx = drX(d0[10]), Tz = drY(d0[11]);
  ctx.save(); ctx.strokeStyle = C.red; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(Tx - 10, Tz); ctx.lineTo(Tx + 10, Tz); ctx.moveTo(Tx, Tz - 10); ctx.lineTo(Tx, Tz + 10); ctx.stroke();
  dot(Tx, Tz, 14, null, C.red); ctx.restore();
  ds.forEach((d, s) => {
    push(st.trail[s], [drX(d[0]), drY(d[1])], 400);
    line(st.trail[s], state.compare ? SLOT[s].soft : 'rgba(29,36,51,0.25)', 2);
    const np = d[18];
    if (np > 0) {
      const pred = []; for (let i = 0; i < np; i++) pred.push([drX(d[19 + 2 * i]), drY(d[20 + 2 * i])]);
      line(pred, state.compare ? SLOT[s].pred : C.purple, 2.5, [5, 5]);
    }
  });
  dot(drX(d0[8]), drY(d0[9]), 5, C.orange); // reference (identical in both slots)
  ds.forEach((d, s) => drDrawBody(d, s));
  if (ds.some((d) => d[13])) text('墜落！リセットしてください', W / 2, 60, C.red, 20, 'center');
}

// ------------------------------------------------------------------ arm
const AR = { s: 125, bx: W / 2, by: 300, L: [1.0, 0.8, 0.6] };
const arX = (x) => AR.bx + x * AR.s, arY = (y) => AR.by - y * AR.s;
const ARM_METRICS = [
  { label: 'RMS 追従誤差', get: (d) => d[17], fmt: (v) => fmtNum(v * 1000, 0, 'mm'), better: 'low' },
  { label: '最大追従誤差', get: (d) => d[18], fmt: (v) => fmtNum(v * 1000, 0, 'mm'), better: 'low' },
  { label: '目標までの距離', get: (d) => d[19], fmt: (v) => fmtNum(v * 1000, 0, 'mm'), better: 'low' },
  { label: '手先の参照誤差 (現在)', get: (d) => d[9], fmt: (v) => fmtNum(v * 1000, 0, 'mm') },
  { label: '関節角 q', get: (d) => d, fmt: (d) => [0, 1, 2].map((i) => (d[i] * 180 / Math.PI).toFixed(0) + '°').join(', ') },
  { label: '時刻 t', get: (d) => d[13], fmt: (v) => fmtNum(v, 1, 's') },
];
function armFk(q) {
  const pts = [[0, 0]]; let phi = 0, x = 0, y = 0;
  for (let i = 0; i < 3; i++) { phi += q[i]; x += AR.L[i] * Math.cos(phi); y += AR.L[i] * Math.sin(phi); pts.push([x, y]); }
  return pts;
}
function arDrawArm(d, slot) {
  const st = state.arm;
  const P = armFk([d[0], d[1], d[2]]).map(([x, y]) => [arX(x), arY(y)]);
  push(st.trail[slot], P[3], 240);
  line(st.trail[slot], state.compare ? SLOT[slot].soft : 'rgba(47,111,222,0.35)', 2);
  const widths = [16, 13, 10];
  const cols = state.compare ? [SLOT[slot].main, SLOT[slot].main, SLOT[slot].main] : [C.ink, '#39445b', '#56627a'];
  ctx.globalAlpha = state.compare ? 0.85 : 1;
  for (let i = 0; i < 3; i++) line([P[i], P[i + 1]], cols[i], widths[i]);
  ctx.globalAlpha = 1;
  for (let i = 0; i < 3; i++) dot(P[i][0], P[i][1], 7, '#fff', C.ink);
  const pr2 = 6 + st.payload * 3;
  dot(P[3][0], P[3][1] + pr2 * 0.4, pr2, st.payload > 0 ? C.orange : '#fff', C.ink);
  if (state.compare) tag(slot, P[2][0] + 16, P[2][1] - 16);
}
function arTorqueBars(d, slot, x0) {
  for (let i = 0; i < 3; i++) {
    const y = 470 + i * 26, r = d[3 + i] / d[14 + i];
    text(`τ${i + 1}`, x0, y + 12, C.muted, 12);
    ctx.fillStyle = '#f1efe9'; ctx.fillRect(x0 + 30, y, 260, 16);
    ctx.fillStyle = Math.abs(r) > 0.98 ? C.red : (state.compare ? SLOT[slot].main : C.accent);
    ctx.fillRect(x0 + 160, y, 130 * Math.max(-1, Math.min(1, r)), 16);
    line([[x0 + 160, y - 2], [x0 + 160, y + 18]], C.muted, 1);
    text(`${d[3 + i].toFixed(0)} N·m`, x0 + 298, y + 12, C.ink, 12);
  }
  if (state.compare) tag(slot, x0 + 160, 456);
}
function arView(ds) {
  const d0 = ds[0];
  clear();
  grid(arX, arY, 0.5, -3.5, -2, 3.5, 2.4);
  ctx.save(); ctx.setLineDash([4, 6]); ctx.strokeStyle = C.muted;
  ctx.beginPath(); ctx.arc(AR.bx, AR.by, 2.4 * AR.s, 0, Math.PI * 2); ctx.stroke(); ctx.restore();
  // reference ghost (identical in both slots)
  line(armFk([d0[6], d0[7], d0[8]]).map(([x, y]) => [arX(x), arY(y)]), 'rgba(240,140,0,0.45)', 10);
  const [tx, ty, reach] = [d0[10], d0[11], d0[12]];
  ctx.save(); ctx.strokeStyle = reach ? C.red : C.muted; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(arX(tx), arY(ty), 12, 0, Math.PI * 2); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(arX(tx) - 6, arY(ty)); ctx.lineTo(arX(tx) + 6, arY(ty)); ctx.moveTo(arX(tx), arY(ty) - 6); ctx.lineTo(arX(tx), arY(ty) + 6); ctx.stroke();
  ctx.restore();
  ctx.fillStyle = '#cfcab9'; ctx.fillRect(AR.bx - 40, AR.by + 10, 80, 14);
  ds.forEach((d, s) => arDrawArm(d, s));
  arrow(W - 50, 40, W - 50, 90, C.muted, 2); text('g', W - 40, 70, C.muted, 13);
  ds.forEach((d, s) => arTorqueBars(d, s, s ? W - 380 : 20));
  if (!reach) text('届かない位置です（最も近い姿勢へ）', W / 2, 40, C.muted, 16, 'center');
}

// ------------------------------------------------------------------ AMR
const AM = { s: 70, ox: 60, w: 12, h: 8 };
const amX = (x) => AM.ox + x * AM.s, amY = (y) => H - y * AM.s;
const amInv = (p) => [(p.x - AM.ox) / AM.s, (H - p.y) / AM.s];
const AMR_METRICS = [
  { label: 'RMS 経路誤差', get: (d) => d[8], fmt: (v) => fmtNum(v * 100, 1, 'cm'), better: 'low' },
  { label: 'ゴールまでの時間', get: (d) => d[11], fmt: (v) => fmtNum(v, 1, 's'), better: 'low' },
  { label: '経路誤差 (現在)', get: (d) => d[7], fmt: (v) => fmtNum(v * 100, 1, 'cm') },
  { label: '速度 v', get: (d) => d[3], fmt: (v) => fmtNum(v, 2, 'm/s') },
  { label: '角速度 ω', get: (d) => d[4], fmt: (v) => fmtNum(v, 2, 'rad/s') },
];
function amDrawRobot(d, slot) {
  const [x, y, th] = d;
  const R = 0.3 * AM.s;
  ctx.save(); ctx.translate(amX(x), amY(y)); ctx.rotate(-th);
  ctx.fillStyle = C.ink; ctx.fillRect(-R * 0.55, -R - 4, R * 1.1, 6); ctx.fillRect(-R * 0.55, R - 2, R * 1.1, 6);
  dot(0, 0, R, state.compare ? SLOT[slot].main : C.accent, C.ink);
  ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.moveTo(R * 0.85, 0); ctx.lineTo(-R * 0.45, -R * 0.42); ctx.lineTo(-R * 0.2, 0); ctx.lineTo(-R * 0.45, R * 0.42); ctx.closePath(); ctx.fill();
  ctx.restore();
  if (state.compare) tag(slot, amX(x) + R + 6, amY(y) - R - 6);
}
function amView(ds) {
  const st = state.amr;
  clear();
  ctx.fillStyle = '#faf9f6'; ctx.fillRect(amX(0), amY(AM.h), AM.w * AM.s, AM.h * AM.s);
  grid(amX, amY, 1, 0, 0, AM.w, AM.h);
  ctx.strokeStyle = C.ink; ctx.lineWidth = 2; ctx.strokeRect(amX(0), amY(AM.h), AM.w * AM.s, AM.h * AM.s);
  line(st.line.map(([a, b]) => [amX(a), amY(b)]), '#b9bfca', 6);
  if (st.drawing) line(st.drawing.map(([a, b]) => [amX(a), amY(b)]), C.accent, 3, [6, 6]);
  ds.forEach((d, s) => {
    push(st.trail[s], [amX(d[0]), amY(d[1])], 1500);
    line(st.trail[s], state.compare ? SLOT[s].soft : 'rgba(47,111,222,0.55)', 2.5);
    const np = d[12];
    if (np > 0) {
      const pred = []; for (let i = 0; i < np; i++) pred.push([amX(d[13 + 2 * i]), amY(d[14 + 2 * i])]);
      line(pred, state.compare ? SLOT[s].pred : C.purple, 2.5, [5, 5]);
    }
  });
  if (Number.isFinite(ds[0][5])) dot(amX(ds[0][5]), amY(ds[0][6]), 6, C.orange);
  ds.forEach((d, s) => amDrawRobot(d, s));
  if (!st.line.length && !st.drawing) text('ドラッグして経路を描いてください', W / 2, 40, C.muted, 18, 'center');
  else if (ds.every((d) => d[9]) && st.line.length) {
    const msg = state.compare
      ? `ゴール！ RMS 経路誤差  A ${(ds[0][8] * 100).toFixed(1)} cm / B ${(ds[1][8] * 100).toFixed(1)} cm`
      : `ゴール！ RMS 経路誤差 ${(ds[0][8] * 100).toFixed(1)} cm`;
    text(msg, W / 2, 40, C.green, 18, 'center');
  }
}
function amrSetPath(pts) {
  if (state.compare) for (const s of [0, 1]) wasm.amr_reset(s); // identical start for a fair race
  let m = 0;
  for (const s of slots()) {
    const d = io();
    const n = Math.min(pts.length, 4000);
    for (let i = 0; i < n; i++) { d[2 * i] = pts[i][0]; d[2 * i + 1] = pts[i][1]; }
    m = wasm.amr_path(s, n, state.amr.vmax);
  }
  const out = io(); // slot 0 starts from the same pose in compare mode, so either line is the reference
  state.amr.line = [];
  for (let i = 0; i < m; i++) state.amr.line.push([out[2 * i], out[2 * i + 1]]);
  if (m > 0) { state.amr.lastPts = pts; state.amr.trail = [[], []]; }
}

// ------------------------------------------------------------------ resets and shared inputs
const all = (fn) => slots().forEach(fn);
function resetCp(start) { [0, 1].forEach((s) => wasm.cp_reset(s, start)); state.cp.hist = [[], []]; }
function resetDr() { [0, 1].forEach((s) => wasm.dr_reset(s)); state.dr.trail = [[], []]; }
function resetArm() { [0, 1].forEach((s) => wasm.arm_reset(s)); state.arm.trail = [[], []]; }
function resetAmr() { [0, 1].forEach((s) => wasm.amr_reset(s)); Object.assign(state.amr, { line: [], trail: [[], []], lastPts: null }); }
function kick() { const v = (Math.random() < 0.5 ? -1 : 1) * 2.5; all((s) => wasm.cp_kick(s, v)); }
function armTarget(x, y) { all((s) => wasm.arm_target(s, x, y)); }
function drTarget(x, z) { all((s) => wasm.dr_target(s, x, z)); }

// ------------------------------------------------------------------ pointer input
const HINTS = {
  cartpole: '← → で台車を押す / 画面の左右を押しても OK',
  drone: 'クリック・ドラッグで目標位置を指定',
  arm: 'クリックで手先の目標を指定',
  amr: 'ドラッグで経路を描く',
};
canvas.addEventListener('pointerdown', (ev) => {
  if (!wasm) return;
  canvas.setPointerCapture(ev.pointerId);
  canvas.focus();
  const p = toLogical(ev);
  if (state.tab === 'cartpole') state.cp.ptr = p.x < W / 2 ? -1 : 1;
  else if (state.tab === 'drone') { state.dr.drag = true; drTarget(...drInv(p)); }
  else if (state.tab === 'arm') armTarget((p.x - AR.bx) / AR.s, (AR.by - p.y) / AR.s);
  else if (state.tab === 'amr') state.amr.drawing = [amInv(p)];
});
canvas.addEventListener('pointermove', (ev) => {
  if (!wasm) return;
  const p = toLogical(ev);
  if (state.tab === 'drone' && state.dr.drag) drTarget(...drInv(p));
  if (state.tab === 'amr' && state.amr.drawing) {
    const q = amInv(p), last = state.amr.drawing[state.amr.drawing.length - 1];
    if (Math.hypot(q[0] - last[0], q[1] - last[1]) > 0.08) state.amr.drawing.push([Math.min(AM.w - 0.3, Math.max(0.3, q[0])), Math.min(AM.h - 0.3, Math.max(0.3, q[1]))]);
  }
});
const endPointer = () => {
  state.cp.ptr = 0;
  state.dr.drag = false;
  if (state.tab === 'amr' && state.amr.drawing) { const pts = state.amr.drawing; state.amr.drawing = null; amrSetPath(pts); }
};
canvas.addEventListener('pointerup', endPointer);
canvas.addEventListener('pointercancel', endPointer);
window.addEventListener('keydown', (e) => {
  if (state.tab !== 'cartpole' || !wasm) return;
  if (e.key === 'ArrowLeft') { state.cp.keys.l = true; e.preventDefault(); }
  if (e.key === 'ArrowRight') { state.cp.keys.r = true; e.preventDefault(); }
  if (e.key === ' ') { kick(); e.preventDefault(); }
});
window.addEventListener('keyup', (e) => {
  if (e.key === 'ArrowLeft') state.cp.keys.l = false;
  if (e.key === 'ArrowRight') state.cp.keys.r = false;
});

// ------------------------------------------------------------------ controls
function setCompare(on) {
  state.compare = on;
  document.body.classList.toggle('compare', on);
  // Start both copies from the same state so the race is fair.
  resetCp(0); resetDr(); resetArm(); resetAmr();
}
function bindControls() {
  document.getElementById('tabs').addEventListener('click', (e) => {
    const b = e.target.closest('button[data-tab]');
    if (!b) return;
    state.tab = b.dataset.tab;
    document.querySelectorAll('#tabs button').forEach((x) => x.setAttribute('aria-selected', String(x === b)));
    document.querySelectorAll('.pane').forEach((p) => { p.hidden = p.dataset.pane !== state.tab; });
    hintEl.textContent = HINTS[state.tab];
    // Restart the fade so the hint shows briefly on every tab change.
    hintEl.classList.remove('show'); void hintEl.offsetWidth; hintEl.classList.add('show');
    history.replaceState(null, '', '#' + state.tab + (state.compare ? '-vs' : ''));
  });
  document.getElementById('compare').addEventListener('change', (e) => {
    setCompare(e.target.checked);
    history.replaceState(null, '', '#' + state.tab + (state.compare ? '-vs' : ''));
  });
  for (const k of ['cp', 'dr', 'arm', 'amr']) {
    seg(`${k}-mode`, (v) => { state[k].mode[0] = v; });
    seg(`${k}-mode-b`, (v) => { state[k].mode[1] = v; });
  }
  document.getElementById('cp-down').onclick = () => resetCp(0);
  document.getElementById('cp-up').onclick = () => resetCp(1);
  document.getElementById('cp-kick').onclick = kick;
  document.querySelectorAll('[data-push]').forEach((b) => {
    const v = Number(b.dataset.push);
    b.addEventListener('pointerdown', () => { state.cp.ptr = v; });
    for (const ev of ['pointerup', 'pointerleave', 'pointercancel']) b.addEventListener(ev, () => { state.cp.ptr = 0; });
  });

  slider('dr-wind', (v) => `${v.toFixed(1)} N`, (v) => { state.dr.wind = v; });
  document.getElementById('dr-gust-l').onclick = () => all((s) => wasm.dr_gust(s, -8, 2));
  document.getElementById('dr-gust-r').onclick = () => all((s) => wasm.dr_gust(s, 8, 2));
  document.getElementById('dr-reset').onclick = resetDr;

  slider('arm-payload', (v) => `${v.toFixed(1)} kg`, (v) => { state.arm.payload = v; });
  document.getElementById('arm-reset').onclick = resetArm;

  slider('amr-v', (v) => `${v.toFixed(1)} m/s`, (v) => { state.amr.vmax = v; });
  document.getElementById('amr-reset').onclick = resetAmr;
  document.getElementById('amr-retry').onclick = () => {
    const pts = state.amr.lastPts;
    [0, 1].forEach((s) => wasm.amr_reset(s));
    state.amr.line = []; state.amr.trail = [[], []];
    if (pts) amrSetPath(pts);
  };

  slider('speed', (v) => `${v.toFixed(2).replace(/0$/, '')}×`, (v) => { state.speed = v; });
  const pause = document.getElementById('pause');
  pause.onclick = () => { state.paused = !state.paused; pause.textContent = state.paused ? '▶ 再開' : '⏸ 一時停止'; };
}

// ------------------------------------------------------------------ main loop
const TABS = {
  cartpole: {
    step: (s, f) => {
      const st = state.cp;
      const k = Math.max(-1, Math.min(1, (st.keys.r ? 1 : 0) - (st.keys.l ? 1 : 0) + st.ptr));
      st.push = k * 15;
      // Manual mode has no actuator, so the hand force is a little stronger there.
      wasm.cp_step(s, st.mode[s], k * (st.mode[s] === 2 ? 20 : 15), f);
    },
    view: cpView, stats: 'cp-stats', metrics: CP_METRICS, ids: ['cp-mode', 'cp-mode-b', 'cp'],
  },
  drone: { step: (s, f) => wasm.dr_step(s, state.dr.mode[s], state.dr.wind, f), view: drView, stats: 'dr-stats', metrics: DR_METRICS, ids: ['dr-mode', 'dr-mode-b', 'dr'] },
  arm: { step: (s, f) => wasm.arm_step(s, state.arm.mode[s], state.arm.payload, f), view: arView, stats: 'arm-stats', metrics: ARM_METRICS, ids: ['arm-mode', 'arm-mode-b', 'arm'] },
  amr: { step: (s, f) => wasm.amr_step(s, state.amr.mode[s], f), view: amView, stats: 'amr-stats', metrics: AMR_METRICS, ids: ['amr-mode', 'amr-mode-b', 'amr'] },
};
let last = performance.now(), statT = 0;
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  const f = state.paused ? 0 : dt * state.speed;
  const tab = TABS[state.tab];
  const ds = slots().map((s) => { tab.step(s, f); return snap(); });
  tab.view(ds);
  if (now - statT > 150) { statT = now; renderStats(tab.stats, tab.metrics, ds, tab.ids); }
  requestAnimationFrame(frame);
}

async function main() {
  fitCanvas();
  window.addEventListener('resize', fitCanvas);
  bindControls();
  const loading = document.getElementById('loading');
  try {
    const res = await fetch('robo_control_web.wasm');
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const { instance } = await WebAssembly.instantiate(await res.arrayBuffer(), {});
    wasm = instance.exports;
  } catch (err) {
    loading.classList.add('error');
    loading.textContent = `WebAssembly の読み込みに失敗しました: ${err.message}`;
    return;
  }
  ioPtr = wasm.io_ptr();
  // #drone-vs opens the drone tab in compare mode.
  const [want, vs] = location.hash.slice(1).split('-');
  const box = document.getElementById('compare');
  box.checked = vs === 'vs';
  setCompare(box.checked);
  loading.remove();
  const btn = document.querySelector(`#tabs button[data-tab="${want}"]`) || document.querySelector('#tabs button');
  btn.click();
  requestAnimationFrame((t) => { last = t; frame(t); });
}
main();
