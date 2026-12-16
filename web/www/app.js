// robo-control playground: drives the WebAssembly simulators and draws them.
'use strict';

const W = 960, H = 560;
const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');
const hintEl = document.getElementById('hint');
const C = {
  ink: '#1d2433', muted: '#8a93a3', line: '#e2e0d9', grid: '#efede7',
  accent: '#2f6fde', orange: '#f08c00', red: '#e03131', green: '#2f9e44', purple: '#7048e8',
};

let wasm = null, ioPtr = 0;
const io = () => new Float64Array(wasm.memory.buffer, ioPtr, 8192);

const state = {
  tab: 'cartpole', paused: false, speed: 1,
  cp: { mode: 0, push: 0, keys: { l: false, r: false }, hist: [] },
  dr: { mode: 0, wind: 0, trail: [], drag: false },
  arm: { mode: 2, payload: 0, trail: [], reachable: true },
  amr: { mode: 0, vmax: 1.2, drawing: null, line: [], lastPts: null, trail: [] },
};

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
function slider(id, fmt, onChange) {
  const el = document.getElementById(id), out = document.getElementById(id + '-v');
  const upd = () => { const v = Number(el.value); out.textContent = fmt(v); onChange(v); };
  el.addEventListener('input', upd);
  upd();
}
function stats(id, rows) {
  document.getElementById(id).innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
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
function text(s, x, y, color = C.ink, size = 13, align = 'left') {
  ctx.fillStyle = color; ctx.font = `${size}px system-ui, sans-serif`; ctx.textAlign = align; ctx.fillText(s, x, y);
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

// ------------------------------------------------------------------ cart-pole
const CP = { s: 180, cx: W / 2, cy: 330, track: 2.4 };
function cpView() {
  const d = io();
  const [p, , th, , u, bal, t, up, l] = d;
  const st = state.cp;
  st.hist.push([th, u]);
  if (st.hist.length > 300) st.hist.shift();
  clear();
  const sx = (x) => CP.cx + x * CP.s;
  // track
  ctx.fillStyle = '#f1efe9'; ctx.fillRect(sx(-CP.track) - 20, CP.cy + 22, (2 * CP.track) * CP.s + 40, 10);
  for (const e of [-1, 1]) { ctx.fillStyle = C.ink; ctx.fillRect(sx(e * CP.track) + (e > 0 ? 14 : -20), CP.cy - 10, 6, 42); }
  for (let x = -2; x <= 2; x++) { line([[sx(x), CP.cy + 32], [sx(x), CP.cy + 40]], C.muted, 1); text(`${x} m`, sx(x), CP.cy + 54, C.muted, 11, 'center'); }
  // cart
  const cx = sx(p), cy = CP.cy;
  ctx.fillStyle = bal ? C.accent : C.ink;
  ctx.beginPath(); ctx.roundRect(cx - 44, cy - 16, 88, 32, 6); ctx.fill();
  dot(cx - 26, cy + 18, 7, '#444'); dot(cx + 26, cy + 18, 7, '#444');
  // pole (theta = 0 upright, positive leans towards +x)
  const L = l * CP.s * 2.2; // drawn 2.2x for visibility (pendulum point mass at l)
  const bx = cx + L * Math.sin(th), by = cy - L * Math.cos(th);
  line([[cx, cy], [bx, by]], C.ink, 6);
  dot(bx, by, 13, C.orange, C.ink);
  dot(cx, cy, 5, '#fff', C.ink);
  // forces
  if (Math.abs(u) > 0.2) arrow(cx, cy, cx + u * 4, cy, C.accent, 4);
  if (Math.abs(st.push) > 0.1) arrow(cx - Math.sign(st.push) * 120, cy - 40, cx - Math.sign(st.push) * 50, cy - 40, C.red, 5);
  // strip chart
  stripChart(16, 400, 440, 140, [{ data: st.hist.map((h) => h[0]), color: C.orange }], -Math.PI, Math.PI, 'θ [rad]  (0 = 倒立)');
  stripChart(W - 456, 400, 440, 140, [{ data: st.hist.map((h) => h[1]), color: C.accent }], -22, 22, 'u [N]  (actuator)');
  text(up > 2 ? `倒立 ${up.toFixed(1)} s 継続中 🎉` : '', W / 2, 40, C.green, 18, 'center');
  return [['時刻 t', `${t.toFixed(1)} s`], ['台車位置 p', `${p.toFixed(2)} m`], ['角度 θ', `${(th * 180 / Math.PI).toFixed(1)}°`],
    ['入力 u', `${u.toFixed(1)} N`], ['状態', bal ? 'LQR 安定化中' : (st.mode === 0 ? '振り上げ中' : '—')], ['倒立継続', `${up.toFixed(1)} s`]];
}
function cpStep(frame) {
  const st = state.cp;
  const k = (st.keys.r ? 1 : 0) - (st.keys.l ? 1 : 0) + st.ptr;
  st.push = Math.max(-1, Math.min(1, k)) * (st.mode === 2 ? 20 : 15);
  wasm.cp_step(st.mode, st.push, frame);
}
state.cp.ptr = 0;

// ------------------------------------------------------------------ drone
const DR = { s: 80, w: 12, h: 7 };
const drX = (x) => x * DR.s, drY = (z) => H - 0.0 * DR.s - z * DR.s;
const drInv = (p) => [p.x / DR.s, (H - p.y) / DR.s];
const windParticles = Array.from({ length: 70 }, () => [Math.random() * W, Math.random() * (H - 40)]);
function drView() {
  const d = io();
  const [x, z, th, vx, vz, , fl, fr, rx, rz, tx, tz, t, crashed, gust] = d;
  const np = d[15];
  const st = state.dr;
  st.trail.push([drX(x), drY(z)]);
  if (st.trail.length > 400) st.trail.shift();
  clear();
  grid(drX, drY, 1, 0, 0, DR.w, DR.h);
  // wind streaks
  const wtot = st.wind + gust;
  ctx.save(); ctx.strokeStyle = 'rgba(47,111,222,0.25)'; ctx.lineWidth = 1.5;
  for (const p of windParticles) {
    p[0] += wtot * 1.6; if (p[0] > W) p[0] -= W; if (p[0] < 0) p[0] += W;
    if (Math.abs(wtot) > 0.15) { ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(p[0] - wtot * 6, p[1]); ctx.stroke(); }
  }
  ctx.restore();
  // ground
  ctx.fillStyle = '#e9e5da'; ctx.fillRect(0, drY(0.0) - 4, W, 8);
  // target, reference, trail
  ctx.save(); ctx.strokeStyle = C.red; ctx.lineWidth = 2;
  const Tx = drX(tx), Tz = drY(tz);
  ctx.beginPath(); ctx.moveTo(Tx - 10, Tz); ctx.lineTo(Tx + 10, Tz); ctx.moveTo(Tx, Tz - 10); ctx.lineTo(Tx, Tz + 10); ctx.stroke();
  dot(Tx, Tz, 14, null, C.red); ctx.restore();
  line(st.trail, 'rgba(29,36,51,0.25)', 2);
  if (np > 0) {
    const pred = []; for (let i = 0; i < np; i++) pred.push([drX(d[16 + 2 * i]), drY(d[17 + 2 * i])]);
    line(pred, C.purple, 2.5, [5, 5]);
  }
  dot(drX(rx), drY(rz), 5, C.orange);
  // body: theta positive tilts thrust to -x, i.e. counter-clockwise on screen
  const bx = drX(x), bz = drY(z), half = 34;
  ctx.save(); ctx.translate(bx, bz); ctx.rotate(-th);
  ctx.fillStyle = crashed ? C.red : C.ink;
  ctx.beginPath(); ctx.roundRect(-half, -4, 2 * half, 8, 3); ctx.fill();
  ctx.beginPath(); ctx.roundRect(-10, -9, 20, 12, 4); ctx.fill();
  for (const [sgn, f] of [[-1, fl], [1, fr]]) {
    ctx.fillStyle = '#9aa3b2'; ctx.fillRect(sgn * half - 14, -12, 28, 3);
    arrow(sgn * half, -14, sgn * half, -14 - f * 5, C.accent, 3);
  }
  ctx.restore();
  if (crashed) text('墜落！リセットしてください', W / 2, 60, C.red, 20, 'center');
  return [['時刻 t', `${t.toFixed(1)} s`], ['位置 (x, z)', `${x.toFixed(2)}, ${z.toFixed(2)} m`], ['姿勢 θ', `${(th * 180 / Math.PI).toFixed(1)}°`],
    ['速度', `${Math.hypot(vx, vz).toFixed(2)} m/s`], ['推力 L / R', `${fl.toFixed(1)} / ${fr.toFixed(1)} N`],
    ['目標誤差', `${Math.hypot(x - tx, z - tz).toFixed(2)} m`], ['外乱', `${(st.wind + gust).toFixed(1)} N`]];
}

// ------------------------------------------------------------------ arm
const AR = { s: 125, bx: W / 2, by: 300, L: [1.0, 0.8, 0.6] };
const arX = (x) => AR.bx + x * AR.s, arY = (y) => AR.by - y * AR.s;
function armFk(q) {
  const pts = [[0, 0]]; let phi = 0, x = 0, y = 0;
  for (let i = 0; i < 3; i++) { phi += q[i]; x += AR.L[i] * Math.cos(phi); y += AR.L[i] * Math.sin(phi); pts.push([x, y]); }
  return pts;
}
function arView() {
  const d = io();
  const q = [d[0], d[1], d[2]], tau = [d[3], d[4], d[5]], qr = [d[6], d[7], d[8]];
  const [err, tx, ty, reach, t] = [d[9], d[10], d[11], d[12], d[13]];
  const tmax = [d[14], d[15], d[16]];
  const st = state.arm;
  clear();
  grid(arX, arY, 0.5, -3.5, -2, 3.5, 2.4);
  // workspace
  ctx.save(); ctx.setLineDash([4, 6]); ctx.strokeStyle = C.muted;
  ctx.beginPath(); ctx.arc(AR.bx, AR.by, 2.4 * AR.s, 0, Math.PI * 2); ctx.stroke(); ctx.restore();
  // reference ghost
  const pr = armFk(qr).map(([x, y]) => [arX(x), arY(y)]);
  line(pr, 'rgba(240,140,0,0.45)', 10);
  // target
  ctx.save(); ctx.strokeStyle = reach ? C.red : C.muted; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(arX(tx), arY(ty), 12, 0, Math.PI * 2); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(arX(tx) - 6, arY(ty)); ctx.lineTo(arX(tx) + 6, arY(ty)); ctx.moveTo(arX(tx), arY(ty) - 6); ctx.lineTo(arX(tx), arY(ty) + 6); ctx.stroke();
  ctx.restore();
  // trail
  const P = armFk(q).map(([x, y]) => [arX(x), arY(y)]);
  st.trail.push(P[3]); if (st.trail.length > 240) st.trail.shift();
  line(st.trail, 'rgba(47,111,222,0.35)', 2);
  // base
  ctx.fillStyle = '#cfcab9'; ctx.fillRect(AR.bx - 40, AR.by + 10, 80, 14);
  // links
  const widths = [16, 13, 10];
  for (let i = 0; i < 3; i++) line([P[i], P[i + 1]], i === 0 ? C.ink : (i === 1 ? '#39445b' : '#56627a'), widths[i]);
  for (let i = 0; i < 3; i++) dot(P[i][0], P[i][1], 7, '#fff', C.ink);
  // payload
  const pr2 = 6 + st.payload * 3;
  dot(P[3][0], P[3][1] + pr2 * 0.4, pr2, st.payload > 0 ? C.orange : '#fff', C.ink);
  // gravity hint
  arrow(W - 50, 40, W - 50, 90, C.muted, 2); text('g', W - 40, 70, C.muted, 13);
  // torque bars
  for (let i = 0; i < 3; i++) {
    const y = 470 + i * 26, r = tau[i] / tmax[i];
    text(`τ${i + 1}`, 20, y + 12, C.muted, 12);
    ctx.fillStyle = '#f1efe9'; ctx.fillRect(50, y, 300, 16);
    ctx.fillStyle = Math.abs(r) > 0.98 ? C.red : C.accent;
    ctx.fillRect(200, y, 150 * Math.max(-1, Math.min(1, r)), 16);
    line([[200, y - 2], [200, y + 18]], C.muted, 1);
    text(`${tau[i].toFixed(0)} N·m`, 360, y + 12, C.ink, 12);
  }
  if (!reach) text('届かない位置です（最も近い姿勢へ）', W / 2, 40, C.muted, 16, 'center');
  return [['時刻 t', `${t.toFixed(1)} s`], ['手先の参照誤差', `${(err * 1000).toFixed(0)} mm`],
    ['関節角 q', q.map((v) => (v * 180 / Math.PI).toFixed(0) + '°').join(', ')], ['ペイロード', `${st.payload.toFixed(1)} kg`]];
}

// ------------------------------------------------------------------ AMR
const AM = { s: 70, ox: 60, w: 12, h: 8 };
const amX = (x) => AM.ox + x * AM.s, amY = (y) => H - y * AM.s;
const amInv = (p) => [(p.x - AM.ox) / AM.s, (H - p.y) / AM.s];
function amView() {
  const d = io();
  const [x, y, th, vel, w, rx, ry, cte, rms, done, t] = d;
  const np = d[11];
  const st = state.amr;
  st.trail.push([amX(x), amY(y)]); if (st.trail.length > 1500) st.trail.shift();
  clear();
  ctx.fillStyle = '#faf9f6'; ctx.fillRect(amX(0), amY(AM.h), AM.w * AM.s, AM.h * AM.s);
  grid(amX, amY, 1, 0, 0, AM.w, AM.h);
  ctx.strokeStyle = C.ink; ctx.lineWidth = 2; ctx.strokeRect(amX(0), amY(AM.h), AM.w * AM.s, AM.h * AM.s);
  line(st.line.map(([a, b]) => [amX(a), amY(b)]), '#b9bfca', 6);
  if (st.drawing) line(st.drawing.map(([a, b]) => [amX(a), amY(b)]), C.accent, 3, [6, 6]);
  line(st.trail, 'rgba(47,111,222,0.55)', 2.5);
  if (np > 0) {
    const pred = []; for (let i = 0; i < np; i++) pred.push([amX(d[12 + 2 * i]), amY(d[13 + 2 * i])]);
    line(pred, C.purple, 2.5, [5, 5]);
  }
  if (Number.isFinite(rx)) dot(amX(rx), amY(ry), 6, C.orange);
  // robot
  const R = 0.3 * AM.s;
  ctx.save(); ctx.translate(amX(x), amY(y)); ctx.rotate(-th);
  ctx.fillStyle = C.ink; ctx.fillRect(-R * 0.55, -R - 4, R * 1.1, 6); ctx.fillRect(-R * 0.55, R - 2, R * 1.1, 6);
  dot(0, 0, R, C.accent, C.ink);
  ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.moveTo(R * 0.85, 0); ctx.lineTo(-R * 0.45, -R * 0.42); ctx.lineTo(-R * 0.2, 0); ctx.lineTo(-R * 0.45, R * 0.42); ctx.closePath(); ctx.fill();
  ctx.restore();
  if (!st.line.length && !st.drawing) text('ドラッグして経路を描いてください', W / 2, 40, C.muted, 18, 'center');
  if (done && st.line.length) text(`ゴール！ RMS 経路誤差 ${(rms * 100).toFixed(1)} cm`, W / 2, 40, C.green, 18, 'center');
  return [['時刻 t', `${t.toFixed(1)} s`], ['速度 v / ω', `${vel.toFixed(2)} m/s, ${w.toFixed(2)} rad/s`],
    ['経路誤差 (現在)', `${(cte * 100).toFixed(1)} cm`], ['経路誤差 (RMS)', `${(rms * 100).toFixed(1)} cm`]];
}
function amrSetPath(pts) {
  const d = io();
  const n = Math.min(pts.length, 4000);
  for (let i = 0; i < n; i++) { d[2 * i] = pts[i][0]; d[2 * i + 1] = pts[i][1]; }
  const m = wasm.amr_path(n, state.amr.vmax);
  const out = io();
  state.amr.line = [];
  for (let i = 0; i < m; i++) state.amr.line.push([out[2 * i], out[2 * i + 1]]);
  if (m > 0) { state.amr.lastPts = pts; state.amr.trail = []; }
}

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
  else if (state.tab === 'drone') { state.dr.drag = true; wasm.dr_target(...drInv(p)); }
  else if (state.tab === 'arm') { const [x, y] = [(p.x - AR.bx) / AR.s, (AR.by - p.y) / AR.s]; state.arm.reachable = !!wasm.arm_target(x, y); }
  else if (state.tab === 'amr') state.amr.drawing = [amInv(p)];
});
canvas.addEventListener('pointermove', (ev) => {
  if (!wasm) return;
  const p = toLogical(ev);
  if (state.tab === 'drone' && state.dr.drag) wasm.dr_target(...drInv(p));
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
  if (state.tab !== 'cartpole') return;
  if (e.key === 'ArrowLeft') { state.cp.keys.l = true; e.preventDefault(); }
  if (e.key === 'ArrowRight') { state.cp.keys.r = true; e.preventDefault(); }
  if (e.key === ' ') { wasm && wasm.cp_kick((Math.random() < 0.5 ? -1 : 1) * 2.5); e.preventDefault(); }
});
window.addEventListener('keyup', (e) => {
  if (e.key === 'ArrowLeft') state.cp.keys.l = false;
  if (e.key === 'ArrowRight') state.cp.keys.r = false;
});

// ------------------------------------------------------------------ controls
function bindControls() {
  document.getElementById('tabs').addEventListener('click', (e) => {
    const b = e.target.closest('button[data-tab]');
    if (!b) return;
    state.tab = b.dataset.tab;
    document.querySelectorAll('#tabs button').forEach((x) => x.setAttribute('aria-selected', String(x === b)));
    document.querySelectorAll('.pane').forEach((p) => { p.hidden = p.dataset.pane !== state.tab; });
    hintEl.textContent = HINTS[state.tab];
    location.hash = state.tab;
  });
  seg('cp-mode', (v) => { state.cp.mode = v; });
  document.getElementById('cp-down').onclick = () => { wasm.cp_reset(0); state.cp.hist = []; };
  document.getElementById('cp-up').onclick = () => { wasm.cp_reset(1); state.cp.hist = []; };
  document.getElementById('cp-kick').onclick = () => wasm.cp_kick((Math.random() < 0.5 ? -1 : 1) * 2.5);
  document.querySelectorAll('[data-push]').forEach((b) => {
    const v = Number(b.dataset.push);
    b.addEventListener('pointerdown', () => { state.cp.ptr = v; });
    for (const ev of ['pointerup', 'pointerleave', 'pointercancel']) b.addEventListener(ev, () => { state.cp.ptr = 0; });
  });

  seg('dr-mode', (v) => { state.dr.mode = v; });
  slider('dr-wind', (v) => `${v.toFixed(1)} N`, (v) => { state.dr.wind = v; });
  document.getElementById('dr-gust-l').onclick = () => wasm.dr_gust(-8, 2);
  document.getElementById('dr-gust-r').onclick = () => wasm.dr_gust(8, 2);
  document.getElementById('dr-reset').onclick = () => { wasm.dr_reset(); state.dr.trail = []; };

  seg('arm-mode', (v) => { state.arm.mode = v; });
  slider('arm-payload', (v) => `${v.toFixed(1)} kg`, (v) => { state.arm.payload = v; });
  document.getElementById('arm-reset').onclick = () => { wasm.arm_reset(); state.arm.trail = []; };

  seg('amr-mode', (v) => { state.amr.mode = v; });
  slider('amr-v', (v) => `${v.toFixed(1)} m/s`, (v) => { state.amr.vmax = v; });
  document.getElementById('amr-reset').onclick = () => { wasm.amr_reset(); Object.assign(state.amr, { line: [], trail: [], lastPts: null }); };
  document.getElementById('amr-retry').onclick = () => {
    const pts = state.amr.lastPts;
    wasm.amr_reset();
    state.amr.line = []; state.amr.trail = [];
    if (pts) amrSetPath(pts);
  };

  slider('speed', (v) => `${v.toFixed(2).replace(/0$/, '')}×`, (v) => { state.speed = v; });
  const pause = document.getElementById('pause');
  pause.onclick = () => { state.paused = !state.paused; pause.textContent = state.paused ? '▶ 再開' : '⏸ 一時停止'; };
}

// ------------------------------------------------------------------ main loop
let last = performance.now(), statT = 0;
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  const f = state.paused ? 0 : dt * state.speed;
  let rows;
  switch (state.tab) {
    case 'cartpole': cpStep(f); rows = cpView(); break;
    case 'drone': wasm.dr_step(state.dr.mode, state.dr.wind, f); rows = drView(); break;
    case 'arm': wasm.arm_step(state.arm.mode, state.arm.payload, f); rows = arView(); break;
    default: wasm.amr_step(state.amr.mode, f); rows = amView();
  }
  if (now - statT > 120) { statT = now; stats({ cartpole: 'cp-stats', drone: 'dr-stats', arm: 'arm-stats', amr: 'amr-stats' }[state.tab], rows); }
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
  wasm.cp_reset(0); wasm.dr_reset(); wasm.arm_reset(); wasm.amr_reset();
  loading.remove();
  const want = location.hash.slice(1);
  const btn = document.querySelector(`#tabs button[data-tab="${want}"]`) || document.querySelector('#tabs button');
  btn.click();
  requestAnimationFrame((t) => { last = t; frame(t); });
}
main();
