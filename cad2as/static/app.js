// The app: what the operator decided lives in S.job (plain JSON); the server plans and checks it.
import { Viewer, COLORS, f32 } from './viewer.js';

const $ = (s) => document.querySelector(s);
const S = {
  cell: null, ranges: null, model: null, job: null, joints: [], plan: null, sel: null, mode: 'select', pend: [], corner: 0, undo: [], redo: [],
  tab: 'steps', hidden: new Set(), tol: 0.5, minLen: 8, showHidden: false, exported: null, planSeq: 0, run: null, time: 0, playing: false, codeOpen: false,
};
let viewer;

// ---- small DOM helpers -----------------------------------------------------------
function h(tag, attrs = {}, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === null || v === undefined || v === false) continue;
    if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else if (k === 'class') e.className = v;
    else if (k in e && !['list', 'type'].includes(k)) { try { e[k] = v; } catch { e.setAttribute(k, v); } } else e.setAttribute(k, v);
  }
  for (const kid of kids.flat(3)) if (kid !== null && kid !== undefined && kid !== false) e.append(kid.nodeType ? kid : String(kid));
  return e;
}
const fill = (el, ...kids) => { el.replaceChildren(...kids.flat(3).filter((k) => k !== null && k !== undefined && k !== false && k !== '')); };
const btn = (t, onclick, cls = '', extra = {}) => h('button', { type: 'button', class: cls, onclick, ...extra }, t);
const fmt = (x, d = 1) => (x === null || x === undefined || !Number.isFinite(x) ? '-' : (Math.abs(x) < 0.5 * 10 ** -d ? 0 : x).toFixed(d));
const clone = (o) => JSON.parse(JSON.stringify(o));

function toast(text, err = false, ms = 5200) {
  const t = h('div', { class: 'toast' + (err ? ' err' : '') }, text);
  $('#toasts').append(t);
  setTimeout(() => t.remove(), err ? Math.max(ms, 9000) : ms);
}
let busyN = 0;
function busy(text) {
  busyN++;
  $('#busy').hidden = false;
  $('#busy em').textContent = text;
  return () => { busyN--; if (busyN <= 0) { busyN = 0; $('#busy').hidden = true; } };
}

async function api(name, body, text) {
  const done = text ? busy(text) : () => {};
  try {
    const r = await fetch('/api/' + name, body === undefined ? {} : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    const j = await r.json();
    if (!r.ok) throw new Error(j.error || r.statusText);
    return j;
  } catch (e) {
    throw e instanceof TypeError ? new Error('The cad2as program is not running. Start it again and reload this page.') : e;
  } finally { done(); }
}
const safe = (fn) => async (...a) => { try { return await fn(...a); } catch (e) { toast(e.message, true); return undefined; } };

// ---- job editing -----------------------------------------------------------------
const setups = () => (S.job ? S.job.setups : []);
const findOp = (id) => { for (const st of setups()) { const i = st.ops.findIndex((o) => o.id === id); if (i >= 0) return { st, i, op: st.ops[i] }; } return null; };
const curSetup = () => {
  if (S.sel && S.sel.type === 'setup') return setups().find((s) => s.id === S.sel.id) || setups()[0];
  if (S.sel && S.sel.type === 'op') { const f = findOp(S.sel.id); if (f) return f.st; }
  return setups().find((s) => s.id === S.setup) || setups()[0];
};

function edit(fn, { plan = true } = {}) {
  S.undo.push(JSON.stringify(S.job));
  if (S.undo.length > 80) S.undo.shift();
  S.redo = [];
  fn(S.job);
  renumber();
  S.exported = null;
  render();
  if (plan) planSoon();
}
// default names follow the order of the list; names the operator typed stay
function renumber() {
  const n = { weld: 0, via: 0 };
  for (const st of setups()) for (const o of st.ops) {
    if (!(o.type in n)) continue;
    n[o.type]++;
    const word = o.type === 'weld' ? 'Weld' : 'Waypoint';
    if (new RegExp(`^${word} \\d+$`).test(o.name)) o.name = `${word} ${n[o.type]}`;
  }
}
function undo(dir) {
  const a = dir < 0 ? S.undo : S.redo, b = dir < 0 ? S.redo : S.undo;
  if (!a.length) return;
  b.push(JSON.stringify(S.job));
  S.job = JSON.parse(a.pop());
  if (S.sel && S.sel.type === 'op' && !findOp(S.sel.id)) S.sel = null;
  render();
  planSoon();
}

let planTimer = null;
function planSoon(ms = 350) {
  clearTimeout(planTimer);
  S.stale = true;
  planTimer = setTimeout(planNow, ms);
}
const planNow = safe(async () => {
  if (!S.job) return;
  const seq = ++S.planSeq;
  const res = await api('plan', { job: S.job }, 'Planning');
  if (seq !== S.planSeq) return;
  S.stale = false;
  // the server only re-attaches edges; keep the operator's edits made meanwhile
  S.plan = res;
  for (const n of res.notes || []) toast(n, false, 9000);
  loadRun(res.run);
  render();
});

// ---- opening ---------------------------------------------------------------------
async function opened(r, job) {
  S.model = r.model;
  S.job = job || r.job;
  S.joints = [];
  S.plan = null;
  S.sel = null;
  S.undo = [];
  S.redo = [];
  S.pend = [];
  S.hidden = new Set();
  S.exported = null;
  loadRun(null);
  $('#empty').hidden = true;
  $('#toolbar').hidden = false;
  $('#jobname').hidden = false;
  viewer.setModel(S.model);
  applyPlacement();
  viewer.view('iso');
  setMode('select');
  if (r.model.note) toast(r.model.note);
  render();
  planSoon(10);
  await findJoints(true);
}
const uploadFile = safe(async (file) => {
  if (file.name.endsWith('.json')) return openJobFile(file);
  const done = busy('Reading the drawing');
  try {
    const r = await fetch('/api/upload?name=' + encodeURIComponent(file.name), { method: 'POST', body: file });
    const j = await r.json();
    if (!r.ok) throw new Error(j.error);
    await opened(j);
  } finally { done(); }
});
const openPath = safe(async (path) => opened(await api('open', { path }, 'Reading the drawing')));
const openSample = safe(async (name) => opened(await api('sample', { name }, 'Reading the drawing')));
const openJobFile = safe(async (file) => {
  const job = JSON.parse(await file.text());
  const r = await api('job/open', { job }, 'Opening the job');
  await opened(r, r.job);
  (r.notes || []).forEach((n) => toast(n, false, 9000));
});
const openJobName = safe(async (name) => {
  const r = await api('job/open', { name }, 'Opening the job');
  await opened(r, r.job);
  (r.notes || []).forEach((n) => toast(n, false, 9000));
});

const findJoints = safe(async (quiet) => {
  S.searched = !(quiet && S.model.edges.id.length > 3000);
  if (!S.searched) { S.tab = 'joints'; render(); return; }      // big drawing: search when asked
  const r = await api('joints', { job: S.job, tol: S.tol, minLen: S.minLen }, 'Looking for joints');
  S.joints = r.joints;
  if (quiet && !setups().some((s) => s.ops.length) && S.joints.some((j) => j.reachable)) { S.tab = 'joints'; }
  render();
});

// ---- welds and waypoints --------------------------------------------------------------
const usedEdges = () => {
  const m = new Map();
  for (const st of setups()) for (const o of st.ops) if (o.type === 'weld') for (const r of o.refs) m.set(r.edge, [...(m.get(r.edge) || []), [r.s0 ?? 0, r.s1 ?? 1e9, o]]);
  return m;
};
const jointUsed = (j, used) => j.refs.every((r) => (used.get(r.edge) || []).some(([a, b, o]) => a < r.s1 - 0.5 && b > r.s0 + 0.5
  && (!o.out || j.out[0] * o.out[0] + j.out[1] * o.out[1] + j.out[2] * o.out[2] > 0.5)));
const scheduleFor = (kind) => {
  const list = S.cell.schedules;
  const want = kind === 'Butt' ? /butt|mit/i : kind === 'Outside corner' ? /corner/i : /fillet/i;
  return (list.find((s) => want.test(s.name)) || list[0]).no;
};

const addJoints = safe(async (list) => {
  const st = curSetup();
  const fresh = [];
  for (const j of list) {
    const r = await api('weld', { job: S.job, refs: j.refs, out: j.out, schedule: scheduleFor(j.kind) }, 'Adding welds');
    S.job.counter = r.counter;
    r.op.name = `Weld ${setups().flatMap((s) => s.ops).filter((o) => o.type === 'weld').length + fresh.length + 1}`;
    fresh.push(r.op);
  }
  if (!fresh.length) return;
  edit(() => st.ops.push(...fresh));
  select({ type: 'op', id: fresh[fresh.length - 1].id }, list.length > 1 ? false : undefined);
  if (list.length > 1) { S.tab = 'steps'; select({ type: 'setup', id: st.id }); }
});
const addReachable = safe(async (list) => {
  const st = curSetup();
  const r = await api('reach', { job: S.job, setup: st.id, joints: list.map((j) => ({ id: j.id, refs: j.refs, out: j.out, schedule: scheduleFor(j.kind) })) }, `Trying ${list.length} joints`);
  const ok = new Set(r.ok);
  const good = list.filter((j) => ok.has(j.id));
  if (good.length) await addJoints(good);
  const left = list.length - good.length;
  toast(good.length ? `Added ${good.length} welds.${left ? ` The other ${left} are out of reach or overhead in this position. Add a setup and turn the part for them.` : ''}` : 'None of these can be reached in this position. Turn or move the part under Position.', !good.length, 9000);
});
const addPicked = safe(async () => {
  if (!S.pend.length) return;
  const r = await api('weld', { job: S.job, refs: S.pend.map((e) => ({ edge: e })), schedule: 1 }, 'Adding the weld');
  S.job.counter = r.counter;
  r.op.schedule = scheduleFor(r.kind);
  const st = curSetup();
  edit(() => st.ops.push(r.op));
  S.pend = [];
  viewer.setPending([]);
  S.tab = 'steps';
  select({ type: 'op', id: r.op.id }, false);
  hint();
});
const addVia = safe(async (pos, dir) => {
  const r = await api('via', { job: S.job, pos, dir });
  S.job.counter = r.counter;
  const st = curSetup();
  const at = S.sel && S.sel.type === 'op' ? st.ops.findIndex((o) => o.id === S.sel.id) + 1 : st.ops.length;
  edit(() => st.ops.splice(at > 0 ? at : st.ops.length, 0, r.op));
  setMode('select');
  select({ type: 'op', id: r.op.id }, false);
  S.tab = 'steps';
  render();
});
function addSimple(type) {
  const st = curSetup();
  const id = (type === 'pause' ? 'h' : 'a') + (S.job.counter = (S.job.counter || 0) + 1);
  const op = type === 'pause' ? { type, id, name: 'Pause', on: true, text: 'check, then CONTINUE' } : { type, id, name: 'AS lines', on: true, lines: ['; CALL tipclean'] };
  edit(() => st.ops.push(op));
  select({ type: 'op', id });
}
function removeOp(id) {
  const f = findOp(id);
  if (!f) return;
  edit(() => f.st.ops.splice(f.i, 1));
  const next = f.st.ops[Math.min(f.i, f.st.ops.length - 1)];
  select(next ? { type: 'op', id: next.id } : { type: 'setup', id: f.st.id }, false);
}

// ---- selection and modes ------------------------------------------------------------------
function select(sel, focus = false) {
  S.sel = sel;
  if (sel && sel.type === 'setup') S.setup = sel.id;
  if (sel && sel.type === 'op') { const f = findOp(sel.id); if (f) S.setup = f.st.id; }
  applyPlacement();
  render();
  if (focus && sel && sel.type === 'op' && S.plan && S.plan.ops[sel.id] && S.plan.ops[sel.id].paths.length) viewer.focus(S.plan.ops[sel.id].paths.flat());
}
function setMode(m) {
  S.mode = m;
  S.pend = [];
  viewer.setPending([]);
  viewer.setHoverEdge(null);
  S.corner = 0;
  document.querySelectorAll('#modes button').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
  viewer.renderer.domElement.style.cursor = m === 'select' ? '' : 'crosshair';
  hint();
}
function hint() {
  const el = $('#hint');
  el.replaceChildren();
  el.hidden = S.mode === 'select' || !S.model;
  if (S.mode === 'weld') {
    el.append(S.pend.length ? `${S.pend.length} edge${S.pend.length > 1 ? 's' : ''} picked` : 'Click the edges to weld. Pick touching edges to weld them in one pass.');
    if (S.pend.length) el.append(btn('Make weld', addPicked, 'go'), btn('Clear', () => { S.pend = []; viewer.setPending([]); hint(); }));
  } else if (S.mode === 'via') el.append('Click the part where the torch should pass. The waypoint is placed 100 mm above that spot.');
  else if (S.mode === 'corner') el.append(`Click corner ${['O (origin)', 'X (along one side)', 'Y (along the other side)'][S.corner]}. Choose corners you can touch with the wire tip.`);
  if (S.mode !== 'select') el.append(btn('Done', () => setMode('select')));
}

function onHover(p, e) {
  const tip = $('#tip');
  if (!p) { tip.hidden = true; viewer.setHoverEdge(null); return; }
  let text = null;
  if (S.mode === 'weld') {
    viewer.setHoverEdge(p.edge);
    if (p.edge !== null) {
      const i = viewer.edgeIndex.get(p.edge), E = S.model.edges;
      text = `${E.kind[i] === 'circle' ? 'Round edge' : E.kind[i] === 'line' ? 'Edge' : 'Curved edge'} ${fmt(E.len[i])} mm, ${S.model.solids[E.solid[i]].name}`;
    }
  } else if (S.mode === 'corner') {
    viewer.setHoverVertex(p.vertex);
    if (p.vertex) text = p.vertex.map((x) => fmt(x, 1)).join(', ');
  } else if (S.mode === 'via') {
    viewer.setHoverVertex(p.surface ? p.surface.point : null);
  } else if (p.weld) {
    const f = findOp(p.weld);
    if (f) text = f.op.name;
    viewer.setHoverEdge(null);
  } else if (p.joint !== null && p.joint !== undefined) {
    const j = S.joints.find((x) => x.id === p.joint);
    viewer.setHoverLine(j.poly, COLORS[j.kind]);
    text = `${j.kind}, ${fmt(j.length)} mm. Click to add.`;
  } else viewer.setHoverEdge(null);
  tip.hidden = !text;
  if (text) {
    const r = $('#view').getBoundingClientRect();
    tip.textContent = text;
    tip.style.left = Math.min(e.clientX - r.left, r.width - 240) + 'px';
    tip.style.top = e.clientY - r.top + 'px';
  }
}
function onClick(p) {
  if (!S.model) return;
  if (S.mode === 'weld') {
    if (p.edge === null) return;
    const i = S.pend.indexOf(p.edge);
    if (i >= 0) S.pend.splice(i, 1); else S.pend.push(p.edge);
    viewer.setPending(S.pend);
    hint();
  } else if (S.mode === 'via') {
    if (p.surface) addVia(p.surface.point.map((x, i) => +(x + 100 * p.surface.normal[i]).toFixed(1)), null);
  } else if (S.mode === 'corner') {
    if (!p.vertex) return;
    const st = curSetup(), k = 'oxy'[S.corner];
    edit(() => { st.frame[k] = p.vertex.map((x) => +x.toFixed(4)); st.frame.confirmed = false; st.frame.picked = true; }, { plan: S.corner === 2 });
    S.corner++;
    if (S.corner > 2) { setMode('select'); select({ type: 'setup', id: st.id }); } else hint();
  } else if (p.via) select({ type: 'op', id: p.via });
  else if (p.weld) { S.tab = 'steps'; select({ type: 'op', id: p.weld }); } else if (p.joint !== null && p.joint !== undefined) addJoints([S.joints.find((x) => x.id === p.joint)]);
  else select(null);
}

// ---- scene ---------------------------------------------------------------------------------
function applyPlacement() {
  const st = curSetup();
  if (!st || S.playing) return;
  viewer.setPlacement(poseMatrix(st.place.pose));
  S.simSetup = null;          // the next simulated frame puts its own setup back
}
function poseMatrix([x, y, z, o, a, t]) {
  const r = Math.PI / 180, c = Math.cos, s = Math.sin;
  const Rz = (d) => [[c(d * r), -s(d * r), 0], [s(d * r), c(d * r), 0], [0, 0, 1]];
  const Ry = (d) => [[c(d * r), 0, s(d * r)], [0, 1, 0], [-s(d * r), 0, c(d * r)]];
  const mul = (A, B) => A.map((row) => B[0].map((_, j) => row.reduce((q, v, k) => q + v * B[k][j], 0)));
  const R = mul(mul(Rz(o), Ry(a)), Rz(t));
  return [[...R[0], x], [...R[1], y], [...R[2], z], [0, 0, 0, 1]];
}
function opState(op) {
  if (op.on === false) return 'off';
  const iss = issuesOf(op.id);
  if (iss.some((i) => i.level === 'error')) return 'error';
  if (iss.some((i) => i.level === 'warn')) return 'warn';
  return 'ok';
}
const issuesOf = (id) => (S.plan ? S.plan.issues.filter((i) => i.where === id) : []);

function drawScene() {
  if (!S.model) return;
  const st = curSetup();
  applyPlacement();
  viewer.setRoles(S.job.roles || {}, S.hidden);
  const used = usedEdges();
  viewer.layer.joints.visible = S.show.joints;
  viewer.setJoints(S.joints.filter((j) => (j.reachable || S.showHidden) && !(j.oneBody && !S.oneBody) && !jointUsed(j, used)));
  const list = [];
  let n = 0;
  for (const s of setups()) for (const o of s.ops) {
    if (o.type !== 'weld') continue;
    n++;
    const p = S.plan && S.plan.ops[o.id];
    if (s.id !== st.id) continue;
    if (p && p.paths.length) list.push({ id: o.id, n, paths: p.paths, keys: p.keys, state: opState(o) === 'warn' ? 'ok' : opState(o) });
    else list.push({ id: o.id, n, paths: o.refs.map((r) => viewer.edgePolyline(r.edge)).filter((x) => x.length > 1), keys: [], state: opState(o) });
  }
  viewer.setWelds(list, S.sel && S.sel.type === 'op' ? S.sel.id : null);
  const vias = st.ops.filter((o) => o.type === 'via').map((o) => ({ id: o.id, name: o.name, pos: o.pos, bad: opState(o) === 'error' }));
  viewer.setMarks(vias, S.sel && S.sel.type === 'op' ? S.sel.id : null, st.frame);
  const f = S.sel && S.sel.type === 'op' ? findOp(S.sel.id) : null;
  if (f && f.op.type === 'via' && !S.playing) viewer.setGizmo(f.op.pos, (pos) => edit(() => { f.op.pos = pos.map((x) => +x.toFixed(1)); }));
  else viewer.setGizmo(null);
  drawAir();
  viewer.robot.root.visible = S.show.robot;
  viewer.robot.setFaded(!S.playing && !S.run && !S.plan);
  if (!S.playing) {
    const p = f && S.plan && S.plan.ops[f.op.id];
    const sim = S.run && S.time > 0 ? S.run.setup[frameAt(S.time).hi] : null;
    if (p && p.qMid) { viewer.robot.setJoints(p.qMid); viewer.robot.setArc(false); } else if (sim === st.id) { showTime(S.time); applyPlacement(); }
    else if (S.cell) { viewer.robot.setJoints(S.cell.robot.home); viewer.robot.setArc(false); }
  }
  viewer.dirty = true;
}

// ---- simulation --------------------------------------------------------------------------------
function loadRun(r) {
  S.playing = false;
  S.time = 0;
  $('#play').textContent = 'Run';
  $('#sim').hidden = !r;
  if (!r) { S.run = null; S.airRuns = []; viewer.setAir([]); return; }
  const q = f32(r.q), tcp = f32(r.tcp), t = f32(r.t);
  S.run = { t, q, tcp, arc: r.arc, op: r.op, setup: r.setup, prog: r.prog, line: r.line, n: r.n, end: t[r.n - 1] };
  const runs = [];
  let cur = [];
  for (let i = 0; i < r.n; i++) {
    if (i && r.setup[i] !== r.setup[i - 1]) { if (cur.length > 1) runs.push(cur); cur = []; }
    if (r.arc[i]) { if (cur.length > 1) runs.push(cur); cur = []; continue; }
    if (!cur.length) cur.setup = r.setup[i];
    if (!cur.length && i) cur.push(Array.from(tcp.subarray(3 * i - 3, 3 * i)));
    cur.push(Array.from(tcp.subarray(3 * i, 3 * i + 3)));
  }
  if (cur.length > 1) runs.push(cur);
  S.airRuns = runs;
  drawAir();
  $('#scrub').value = 0;
  simText(0);
}
function drawAir() {
  const st = S.playing && S.simSetup ? S.simSetup : (curSetup() || {}).id;
  viewer.setAir(S.show.air ? (S.airRuns || []).filter((r) => r.setup === st) : []);
}
function frameAt(t) {
  const R = S.run;
  let lo = 0, hi = R.n - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (R.t[m] <= t) lo = m; else hi = m; }
  const f = R.t[hi] > R.t[lo] ? Math.min(1, Math.max(0, (t - R.t[lo]) / (R.t[hi] - R.t[lo]))) : 1;
  return { lo, hi, f, k: f > 0.5 ? hi : lo };
}
function showTime(t) {
  const R = S.run;
  if (!R) return;
  S.time = Math.max(0, Math.min(R.end, t));
  const { lo, hi, f } = frameAt(S.time);
  const q = [];
  for (let j = 0; j < 6; j++) q.push(R.q[6 * lo + j] * (1 - f) + R.q[6 * hi + j] * f);
  viewer.robot.setJoints(q);
  viewer.robot.setArc(!!(R.arc[hi] && R.arc[lo]));
  const sid = R.setup[hi];
  if (sid !== S.simSetup) {
    S.simSetup = sid;
    const p = S.plan.setups.find((x) => x.id === sid);
    if (p && p.pose) viewer.setPlacement(p.pose);
    drawAir();
  }
  $('#scrub').value = Math.round(1000 * S.time / R.end);
  simText(hi);
  viewer.dirty = true;
}
function simText(k) {
  const R = S.run;
  $('#simtime').textContent = `${clock(S.time)} / ${clock(R.end)}`;
  const f = R.op[k] ? findOp(R.op[k]) : null;
  $('#simwhere').textContent = `${R.prog[k] || ''}${f ? '  ' + f.op.name : ''}${R.arc[k] ? '  welding' : ''}`;
  if (S.codeOpen) markLine(R.prog[k], R.line[k]);
}
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
function play(on) {
  if (!S.run) return;
  S.playing = on;
  $('#play').textContent = on ? 'Pause' : 'Run';
  if (on) {
    if (S.time >= S.run.end - 0.01) S.time = 0;
    S.simSetup = null;
    S.last = performance.now();
    viewer.setGizmo(null);
  } else { S.simSetup = null; }
}
function tick() {
  if (!S.playing || !S.run) return;
  const now = performance.now();
  const dt = Math.min(0.1, (now - S.last) / 1000) * +$('#simspeed').value;
  S.last = now;
  showTime(S.time + dt);
  if (S.time >= S.run.end) play(false);
}

// ---- rendering -----------------------------------------------------------------------------------
function render() {
  $('#btn-export').disabled = !(S.plan && S.plan.as);
  if (S.job) {
    if (document.activeElement !== $('#jobid')) $('#jobid').value = S.job.id;
    if (document.activeElement !== $('#jobtitle')) $('#jobtitle').value = S.job.title;
  }
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === S.tab));
  for (const t of ['steps', 'joints', 'parts']) $('#pane-' + t).hidden = t !== S.tab;
  renderFlow();
  renderSteps();
  renderJoints();
  renderParts();
  renderInspector();
  renderChecks();
  drawScene();
  if (S.codeOpen) renderCode();
}

function renderFlow() {
  const nw = setups().flatMap((s) => s.ops).filter((o) => o.type === 'weld' && o.on !== false).length;
  const errs = S.plan ? S.plan.issues.filter((i) => i.level === 'error').length : 0;
  const placed = setups().length && setups().every((s) => s.frame.confirmed);
  const checked = S.plan && !S.stale && !errs && S.plan.verify && S.plan.verify.ok && nw;
  const items = [
    ['Drawing', !!S.model, () => $('#file').click()],
    ['Welds', nw > 0, () => { S.tab = 'joints'; render(); }],
    ['Position', placed, () => { const s = curSetup(); if (s) select({ type: 'setup', id: s.id }); }],
    ['Check', checked, () => $('#checks').scrollTo({ top: 0 }), errs > 0],
    ['Program', !!S.exported, () => openCode(!S.codeOpen)],
  ];
  const now = items.findIndex((x) => !x[1]);
  $('#flow').replaceChildren(...items.map(([t, done, go, bad], i) => h('button', { type: 'button', class: bad ? 'bad' + (i === now ? ' now' : '') : done ? 'done' : i === now ? 'now' : '', onclick: go, title: t },
    h('i', {}, bad ? '!' : done ? '\u2713' : i + 1), h('span', {}, t))));
}

function renderSteps() {
  const pane = $('#pane-steps');
  if (!S.job) { pane.replaceChildren(h('p', { class: 'note' }, 'The welds and waypoints appear here in the order the robot runs them.')); return; }
  let n = 0;
  pane.replaceChildren(...setups().map((st) => {
    const ext = S.cell.robot.axes > 6 ? (st.ext.mode === 'set' ? 'axes set' : 'axes held') : null;
    const head = h('div', { class: 'sethead' + (S.sel && S.sel.type === 'setup' && S.sel.id === st.id ? ' sel' : ''), tabIndex: 0, onclick: () => select({ type: 'setup', id: st.id }),
      onkeydown: (e) => { if (e.key === 'Enter') select({ type: 'setup', id: st.id }); } },
    h('b', {}, st.name), h('span', { class: 'tag ' + (st.frame.confirmed ? 'ok' : 'warn') }, st.frame.confirmed ? 'corners set' : 'set corners'),
    ext && h('span', { class: 'tag' }, ext));
    const rows = st.ops.map((o) => {
      if (o.type === 'weld') n++;
      const p = S.plan && S.plan.ops[o.id];
      const state = opState(o);
      const meta = o.type === 'weld' ? (p && p.length ? `${p.kind} ${fmt(p.length, 0)} mm, schedule ${o.schedule}${o.stitch ? ', stitched' : ''}` : `schedule ${o.schedule}`)
        : o.type === 'via' ? `${o.motion === 'L' ? 'straight' : 'joint move'}, ${o.pos.map((x) => fmt(x, 0)).join(' ')}` : o.type === 'pause' ? o.text : (o.lines || []).join(' ');
      const flag = state === 'off' ? 'off' : state === 'error' ? 'fix' : state === 'warn' ? 'check' : o.type === 'weld' && p && p.ok ? '\u2713' : '';
      const li = h('li', { class: `op ${o.type} ${state}${S.sel && S.sel.type === 'op' && S.sel.id === o.id ? ' sel' : ''}`, draggable: true, tabIndex: 0,
        onclick: () => select({ type: 'op', id: o.id }), ondblclick: () => select({ type: 'op', id: o.id }, true),
        onkeydown: (e) => { if (e.key === 'Enter') select({ type: 'op', id: o.id }); if (e.altKey && (e.key === 'ArrowUp' || e.key === 'ArrowDown')) { e.preventDefault(); moveOp(o.id, e.key === 'ArrowUp' ? -1 : 1); } } },
      h('div', { class: 'ic' }, o.type === 'weld' ? n : o.type === 'via' ? '\u2022' : o.type === 'pause' ? 'II' : 'AS'),
      h('div', { class: 't' }, h('b', {}, o.name), h('span', {}, meta)),
      h('span', { class: 'st ' + state }, flag));
      li.addEventListener('dragstart', (e) => { S.drag = o.id; li.classList.add('drag'); e.dataTransfer.effectAllowed = 'move'; });
      li.addEventListener('dragend', () => { li.classList.remove('drag'); document.querySelectorAll('.op.over').forEach((x) => x.classList.remove('over')); });
      li.addEventListener('dragover', (e) => { e.preventDefault(); li.classList.add('over'); });
      li.addEventListener('dragleave', () => li.classList.remove('over'));
      li.addEventListener('drop', (e) => { e.preventDefault(); dropOp(S.drag, o.id); });
      return li;
    });
    const tail = h('div', { class: 'addrow' },
      btn('Waypoint', () => { select({ type: 'setup', id: st.id }); setMode('via'); }, 'small'),
      btn('Pause', () => { S.setup = st.id; addSimple('pause'); }, 'small'), btn('AS lines', () => { S.setup = st.id; addSimple('as'); }, 'small'),
      st.ops.filter((o) => o.type === 'weld').length > 1 && btn('Shorten path', () => autoOrder(st.id), 'small', { title: 'Reorder the welds to shorten the air moves' }));
    tail.addEventListener('dragover', (e) => e.preventDefault());
    tail.addEventListener('drop', () => dropOp(S.drag, null, st.id));
    return h('div', { class: 'setup' }, head, rows.length ? h('ul', { class: 'ops' }, rows) : h('p', { class: 'note' }, 'No welds yet. Add them from Joints, or use Pick weld above the view.'), tail);
  }), h('div', { class: 'addrow' }, btn('Add setup', addSetup, 'ghost small', { title: 'Another position of the part, for example turned over on the positioner' })));
}
function moveOp(id, d) {
  const f = findOp(id);
  const j = f.i + d;
  if (j < 0 || j >= f.st.ops.length) return;
  edit(() => { const [o] = f.st.ops.splice(f.i, 1); f.st.ops.splice(j, 0, o); });
}
function dropOp(id, before, setupId) {
  if (!id || id === before) return;
  edit(() => {
    const f = findOp(id);
    f.st.ops.splice(f.i, 1);
    if (before) { const t = findOp(before); t.st.ops.splice(t.i, 0, f.op); } else setups().find((s) => s.id === setupId).ops.push(f.op);
  });
}
const addSetup = safe(async () => {
  const r = await api('setup/new', { job: S.job, copy: curSetup() && curSetup().id });
  edit(() => { S.job.setups = r.job.setups; });
  select({ type: 'setup', id: r.id });
});
const autoOrder = safe(async (sid) => {
  const r = await api('order', { job: S.job, setup: sid }, 'Ordering');
  edit(() => { S.job.setups = r.job.setups; });
});

function renderJoints() {
  const pane = $('#pane-joints');
  const used = S.job ? usedEdges() : new Map();
  const open = S.joints.filter((j) => j.reachable && !j.oneBody && !jointUsed(j, used));
  $('#n-joints').textContent = S.joints.length ? open.length || '' : '';
  if (!S.job || S.tab !== 'joints') { if (!S.job) pane.replaceChildren(h('p', { class: 'note' }, 'Places where parts meet are listed here.')); return; }
  const shown = S.joints.filter((j) => (j.reachable || S.showHidden) && (!j.oneBody || S.oneBody));
  const groups = {};
  for (const j of shown) (groups[j.kind] = groups[j.kind] || []).push(j);
  const num = (key, step) => h('input', { type: 'number', value: S[key], step, min: 0, onchange: (e) => { S[key] = Math.max(0.01, +e.target.value || 0.5); findJoints(); } });
  const nHidden = S.joints.filter((j) => !j.reachable && !j.oneBody).length, nOne = S.joints.filter((j) => j.oneBody && j.reachable).length;
  fill(pane,
    h('div', { class: 'jtop' },
      h('div', { class: 'f' }, h('label', {}, 'Largest fit-up gap'), h('div', { class: 'in' }, num('tol', 0.1), h('span', { class: 'u' }, 'mm'))),
      h('div', { class: 'f' }, h('label', {}, 'Shortest joint'), h('div', { class: 'in' }, num('minLen', 1), h('span', { class: 'u' }, 'mm'))),
      nHidden ? h('label', { class: 'chk' }, h('input', { type: 'checkbox', checked: S.showHidden, onchange: (e) => { S.showHidden = e.target.checked; render(); } }), `Show ${nHidden} joints inside tubes or covered`) : null,
      nOne ? h('label', { class: 'chk' }, h('input', { type: 'checkbox', checked: !!S.oneBody, onchange: (e) => { S.oneBody = e.target.checked; render(); } }), `Show ${nOne} inside corners of single bodies`) : null,
      open.length ? btn(`Add the ones the robot can reach here`, () => addReachable(open), 'primary', { title: 'Tries every joint in the present part position and adds those it can weld' }) : null),
    ...Object.entries(groups).map(([k, list]) => {
      const free = list.filter((j) => !jointUsed(j, used));
      return h('div', {}, h('div', { class: 'jgroup' }, h('span', { class: 'sw', style: `background:#${(COLORS[k] ?? COLORS.Edge).toString(16).padStart(6, '0')}` }), `${k} (${list.length})`, h('span', { class: 'grow' }),
        free.length ? btn(`Add ${free.length}`, () => addJoints(free), 'small') : null),
      list.map((j) => {
        const u = jointUsed(j, used);
        const row = h('div', { class: 'jrow' + (u ? ' used' : '') }, h('div', {}, h('b', { title: j.parts.join(' + ') }, j.parts.join(' + ')), h('span', {}, `${fmt(j.length)} mm, ${fmt(j.angle, 0)}\u00b0${j.closed ? ', closed' : ''}${j.reachable ? '' : ', covered'}`)),
          btn('Find', () => viewer.focus(j.poly), 'ghost small'), u ? h('span', {}, 'added') : btn('Add', () => addJoints([j]), 'small'));
        row.addEventListener('mouseenter', () => viewer.setHoverLine(j.poly, COLORS[j.kind]));
        row.addEventListener('mouseleave', () => viewer.setHoverLine(null));
        return row;
      }));
    }),
    !S.searched && h('div', {}, h('p', { class: 'note' }, 'This is a large drawing, so joints are searched when you ask. Set parts you do not weld to Ignore first to speed it up.'), btn('Search for joints', () => findJoints(), 'primary')),
    S.searched && !shown.length ? h('p', { class: 'note' }, S.joints.length ? 'All joints found are hidden by the switches above.' : 'No joints found. Raise the fit-up gap, or use Pick weld above the view to click edges yourself.') : '');
}

function renderParts() {
  const pane = $('#pane-parts');
  if (!S.model || S.tab !== 'parts') return;
  const roles = S.job.roles || {};
  pane.replaceChildren(h('p', { class: 'note' }, 'Fixture is kept clear of but never welded. Ignore leaves it out.'),
    ...S.model.solids.map((s) => h('div', { class: 'prow' }, h('div', {}, h('b', { title: s.name }, s.name), h('span', {}, s.size.map((x) => fmt(x, 1)).join(' x ') + (s.surface ? ', surface only' : ''))),
      h('select', { 'aria-label': 'Role of ' + s.name, onchange: (e) => { edit(() => { S.job.roles = { ...roles, [s.name]: e.target.value }; }); findJoints(); } },
        ['part', 'fixture', 'ignore'].map((r) => h('option', { value: r, selected: (roles[s.name] || 'part') === r }, r[0].toUpperCase() + r.slice(1)))),
      btn(S.hidden.has(s.id) ? 'Show' : 'Hide', () => { if (S.hidden.has(s.id)) S.hidden.delete(s.id); else S.hidden.add(s.id); render(); }, 'ghost small'))));
}

// ---- inspector -----------------------------------------------------------------------------------
const field = (label, input, unit) => h('div', { class: 'f' }, h('label', {}, label), h('div', { class: 'in' }, input, unit !== undefined ? h('span', { class: 'u' }, unit) : null));
function numIn(value, set, o = {}) {
  return h('input', { type: 'number', value: value ?? '', step: o.step ?? 1, min: o.min, max: o.max, placeholder: o.ph ?? '', disabled: o.disabled,
    onchange: (e) => { const t = e.target.value.trim(); if (t === '' && o.empty !== undefined) return set(o.empty); const v = +t; if (!Number.isFinite(v) || t === '') { e.target.value = value ?? ''; return undefined; } return set(o.min !== undefined ? Math.max(o.min, v) : v); } });
}
// paste "x y z o a t" from the controller into any row of six boxes
function pasteRow(box, on) {
  box.addEventListener('paste', (e) => {
    const nums = (e.clipboardData.getData('text').match(/-?\d+(?:\.\d+)?/g) || []).map(Number);
    if (nums.length < 6) return;
    e.preventDefault();
    const inputs = [...box.querySelectorAll('input')];
    nums.slice(0, 6).forEach((v, i) => { inputs[i].value = v; });
    on(nums.slice(0, 6));
  });
  return box;
}
const check = (label, value, set) => h('label', { class: 'chk' }, h('input', { type: 'checkbox', checked: !!value, onchange: (e) => set(e.target.checked) }), label);

function renderInspector() {
  const box = $('#inspector');
  const keep = box.scrollTop;
  if (!S.job) { box.replaceChildren(h('p', { class: 'note' }, 'Details of what you select appear here.')); return; }
  if (S.sel && S.sel.type === 'op') {
    const f = findOp(S.sel.id);
    if (f) { fill(box, ({ weld: weldForm, via: viaForm, pause: pauseForm, as: asForm }[f.op.type])(f.op, f.st)); box.scrollTop = keep; return; }
  }
  const st = curSetup();
  fill(box, st ? setupForm(st) : []);
  box.scrollTop = keep;
}
const nameIn = (op) => h('input', { class: 'wide', value: op.name, 'aria-label': 'Name', onchange: (e) => edit(() => { op.name = e.target.value || op.name; }, { plan: false }) });
const commonRow = (op) => h('div', { class: 'row', style: 'margin-top:8px' },
  op.type === 'weld' && btn('Reverse', () => edit(() => { op.reverse = !op.reverse; }), 'small'),
  op.type === 'weld' && btn('Zoom', () => select({ type: 'op', id: op.id }, true), 'small'),
  btn(op.on === false ? 'Switch on' : 'Switch off', () => edit(() => { op.on = op.on === false; }), 'small'),
  btn('Delete', () => removeOp(op.id), 'small danger'));

function weldForm(op) {
  const p = S.plan && S.plan.ops[op.id];
  const sch = S.cell.schedules.find((s) => s.no === op.schedule) || S.cell.schedules[0];
  const set = (fn) => edit(fn);
  const st = p && p.stats ? p.stats : {};
  const out = [h('h2', {}, nameIn(op)), commonRow(op),
    h('h3', {}, 'Weld schedule'),
    h('div', { class: 'f' }, h('label', {}, 'Schedule'), h('select', { onchange: (e) => set(() => { op.schedule = +e.target.value; }) }, S.cell.schedules.map((s) => h('option', { value: s.no, selected: s.no === op.schedule }, `${s.no}  ${s.name}`)))),
    h('p', { class: 'muted num', style: 'margin:2px 0 0' }, `${sch.speed} cm/min, ${sch.amps} A, ${sch.volts} V${sch.weave_mm ? `, weave ${sch.weave_mm} mm ${sch.weave_hz} Hz` : ''}${sch.qualified ? '' : '. Starting values, not proven.'}`),
    h('h3', {}, 'How much to weld'),
    field('Trim start', numIn(op.trim[0], (v) => set(() => { op.trim[0] = v; }), { min: 0, step: 0.5 }), 'mm'), field('Trim end', numIn(op.trim[1], (v) => set(() => { op.trim[1] = v; }), { min: 0, step: 0.5 }), 'mm'),
    check('Stitch weld', op.stitch, (v) => set(() => { op.stitch = v ? { len: 30, gap: 70 } : null; }))];
  if (op.stitch) out.push(field('Stitch length', numIn(op.stitch.len, (v) => set(() => { op.stitch.len = v; }), { min: 1 }), 'mm'), field('Gap between', numIn(op.stitch.gap, (v) => set(() => { op.stitch.gap = v; }), { min: 0 }), 'mm'));
  if (p && p.closed && !op.stitch) out.push(field('Overlap at the end', numIn(op.overlap, (v) => set(() => { op.overlap = v; }), { min: 0 }), 'mm'));
  out.push(h('h3', {}, 'Torch'),
    field('Work angle', numIn(op.work, (v) => set(() => { op.work = v; }), { empty: null, ph: `${sch.work} (schedule)`, step: 1 }), 'deg'),
    field('Travel angle, + is push', numIn(op.travel, (v) => set(() => { op.travel = v; }), { empty: null, ph: `${sch.travel} (schedule)`, step: 1 }), 'deg'),
    field('Neck direction', numIn(op.roll, (v) => set(() => { op.roll = v; }), { empty: null, ph: p && p.ok ? `${fmt(p.roll, 0)} (chosen)` : 'automatic', step: 15 }), 'deg'),
    h('div', { class: 'f' }, h('label', {}, 'Wrist'), h('select', { onchange: (e) => set(() => { op.wrist = e.target.value ? +e.target.value : null; }) },
      [['', 'Automatic'], ['-1', 'JT5 negative'], ['1', 'JT5 positive']].map(([v, t]) => h('option', { value: v, selected: String(op.wrist ?? '') === v }, t)))),
    field('Offset sideways', numIn((op.offset || [0, 0])[0], (v) => set(() => { op.offset = [v, (op.offset || [0, 0])[1]]; }), { step: 0.5 }), 'mm'),
    field('Offset away from root', numIn((op.offset || [0, 0])[1], (v) => set(() => { op.offset = [(op.offset || [0, 0])[0], v]; }), { step: 0.5 }), 'mm'));
  if (p) {
    const m = (S.plan.map || []).find((x) => x.id === op.id);
    out.push(h('h3', {}, 'Result'), h('div', { class: 'kv' },
      h('span', {}, 'Joint'), h('b', {}, p.kind ? `${p.kind} ${fmt(p.angle, 0)}\u00b0` : '-'), h('span', {}, 'Seam length'), h('b', {}, `${fmt(p.length)} mm`),
      p.ok && h('span', {}, 'Welding position'), p.ok && h('b', {}, st.position || '-'),
      p.ok && h('span', {}, 'Smallest clearance'), p.ok && h('b', {}, p.gap === null ? 'nothing near' : `${fmt(p.gap)} mm (${p.who.toLowerCase().replace(' > ', ' to ')})`),
      p.ok && h('span', {}, 'Closest joint limit'), p.ok && h('b', {}, `JT${st.limit_joint}, ${fmt(st.limit, 0)}\u00b0 left`),
      p.ok && h('span', {}, 'Torch angles used'), p.ok && h('b', {}, `${fmt(st.work, 0)}\u00b0 work, ${fmt(st.travel, 0)}\u00b0 travel`),
      m && h('span', {}, 'Program'), m && h('b', { class: 'mono' }, m.program)));
  }
  return out;
}
function viaForm(op) {
  const set = (fn) => edit(fn);
  const dirMode = !op.dir ? 'same' : 'own';
  return [h('h2', {}, nameIn(op)), commonRow(op), h('h3', {}, 'Where the wire tip passes (drawing coordinates)'),
    h('div', { class: 'three' }, ['X', 'Y', 'Z'].map((t) => h('label', {}, t)), op.pos.map((v, i) => numIn(v, (x) => set(() => { op.pos[i] = x; }), { step: 5 }))),
    h('p', { class: 'muted' }, 'Or drag the arrows in the view.'),
    h('div', { class: 'f' }, h('label', {}, 'Motion'), h('select', { onchange: (e) => set(() => { op.motion = e.target.value; }) }, h('option', { value: 'J', selected: op.motion !== 'L' }, 'Joint move (fast)'), h('option', { value: 'L', selected: op.motion === 'L' }, 'Straight line'))),
    h('div', { class: 'f' }, h('label', {}, 'Torch direction'), h('select', { onchange: (e) => set(() => { op.dir = e.target.value === 'same' ? null : [0, 0, -1]; }) }, h('option', { value: 'same', selected: dirMode === 'same' }, 'Same as next weld'), h('option', { value: 'own', selected: dirMode === 'own' }, 'Set here'))),
    op.dir && h('div', { class: 'three' }, ['Wire X', 'Wire Y', 'Wire Z'].map((t) => h('label', {}, t)), op.dir.map((v, i) => numIn(v, (x) => set(() => { const d = [...op.dir]; d[i] = x; if (Math.hypot(...d) > 1e-6) op.dir = d; }), { step: 0.1 })))];
}
const pauseForm = (op) => [h('h2', {}, nameIn(op)), commonRow(op), h('h3', {}, 'Message on the controller'), h('input', { class: 'wide', value: op.text, onchange: (e) => edit(() => { op.text = e.target.value; }) })];
const asForm = (op) => [h('h2', {}, nameIn(op)), commonRow(op), h('h3', {}, 'AS instructions, one per line'),
  h('textarea', { rows: 6, class: 'mono', spellcheck: false, onchange: (e) => edit(() => { op.lines = e.target.value.split('\n'); }) }, (op.lines || []).join('\n')),
  h('p', { class: 'muted' }, 'Copied into the program as written. Moves made here are not checked.')];

function setupForm(st) {
  const ps = S.plan && S.plan.setups.find((x) => x.id === st.id);
  const i = setups().indexOf(st) + 1;
  const jid = S.job.id;
  const act = safe(async (action) => {
    const r = await api('place', { job: S.job, setup: st.id, action });
    const want = r.job.setups.find((x) => x.id === st.id);
    edit(() => { Object.assign(st, { place: want.place, frame: want.frame }); });
    if (['flat', 'upright', 'frame'].includes(action.kind)) viewer.focus([S.model.lo, S.model.hi]);
  });
  const six = (vals, on, all) => pasteRow(h('div', { class: 'six' }, ['X', 'Y', 'Z', 'O', 'A', 'T'].map((t) => h('label', {}, t)), vals.map((v, k) => h('input', { type: 'number', step: 'any', value: v === null ? '' : +(+v).toFixed(3), onchange: (e) => on(k, +e.target.value) }))), all);
  const fb = ps && ps.frameBase ? ps.frameBase.map((x) => +x) : [null, null, null, null, null, null];
  const reuse = st.frame.mode === 'reuse';
  const out = [h('h2', {}, h('input', { class: 'wide', value: st.name, 'aria-label': 'Setup name', onchange: (e) => edit(() => { st.name = e.target.value || st.name; }, { plan: false }) })),
    h('h3', {}, 'Reference corners'),
    h('p', { class: 'muted', style: 'margin:0 0 4px' }, reuse ? `Not touched for this job. Pick the places where the corners touched for ${st.frame.var || 'the other job'} were: O at the same corner and height, X and Y along the same sides. Only the distances from O may differ.`
      : 'The same three corners are touched on the real part with the wire tip, once. Weld positions are measured from them.'),
    ...['o', 'x', 'y'].map((k) => h('div', { class: 'corner' }, h('i', { class: k }, k.toUpperCase()), h('span', { class: 'num' }, st.frame[k].map((v) => fmt(v, 1)).join(', ')), btn('Pick', () => { select({ type: 'setup', id: st.id }); setMode('corner'); S.corner = 'oxy'.indexOf(k); hint(); }, 'ghost small'))),
    h('div', { class: 'row', style: 'margin-top:4px' }, btn('Pick all three', () => { select({ type: 'setup', id: st.id }); setMode('corner'); }, 'small'), btn('Suggest', () => act({ kind: 'suggest' }), 'small')),
    check(reuse ? 'O, X and Y are at the same places on the fixture' : 'I can touch these three corners on the real part', st.frame.confirmed, (v) => edit(() => { st.frame.confirmed = v; })),
    check('No touching: use a frame that is already taught', reuse, (v) => edit(() => { st.frame.mode = v ? 'reuse' : 'teach'; st.frame.confirmed = false; })),
    reuse && field('Frame', h('input', { type: 'text', class: 'mono', placeholder: 'job.wf1', list: 'frames', value: st.frame.var || '', onchange: (e) => edit(() => { st.frame.var = e.target.value.trim().toLowerCase().replace(/[^a-z0-9._]/g, '').slice(0, 15); st.frame.confirmed = false; }) })),
    reuse && h('datalist', { id: 'frames' }, (S.jobNames || []).filter((n) => n !== jid).map((n) => h('option', { value: `${n}.wf1` }))),
    reuse && h('p', { class: 'muted', style: 'margin:4px 0 0' }, 'For parts held against the same stops: touch the corners once, for the first job, and enter its frame here (job.wf1). The program waits if the track or a positioner is not where it was then.'),
    h('h3', {}, 'Where the part is'),
    h('div', { class: 'row' }, h('span', { class: 'tag ' + (st.place.measured ? 'ok' : 'warn') }, st.place.measured ? 'measured on the robot' : 'estimate'),
      btn('Flat', () => act({ kind: 'flat' }), 'small'), btn('Upright', () => act({ kind: 'upright' }), 'small')),
    h('p', { class: 'muted', style: 'margin:8px 0 4px' }, reuse ? `Work frame in robot base coordinates. Type or paste what POINT ${st.frame.var || 'job.wf1'} shows.` : `Work frame in robot base coordinates. After running ${jid}.cal, type or paste what POINT ${jid}.wf${i} shows.`),
    six(fb, (k, v) => { const x = fb.map((y) => y ?? 0); x[k] = v; act({ kind: 'frame', xyzoat: x }); }, (x) => act({ kind: 'frame', xyzoat: x })),
    h('div', { class: 'row', style: 'margin-top:8px' }, h('span', { class: 'muted' }, 'Turn'), ...['x', 'y', 'z'].map((a) => btn(`${a.toUpperCase()} 90\u00b0`, () => act({ kind: 'turn', axis: a, deg: 90 }), 'small'))),
    h('div', { class: 'row', style: 'margin-top:6px' }, h('span', { class: 'muted' }, 'Move'), ...[['left', [-100, 0, 0]], ['right', [100, 0, 0]], ['closer', [0, -100, 0]], ['away', [0, 100, 0]], ['up', [0, 0, 50]], ['down', [0, 0, -50]]].map(([t, d]) => btn(t, () => act({ kind: 'shift', d }), 'small')))];
  const next = S.cell.robot.axes - 6;
  if (next > 0) {
    out.push(h('h3', {}, 'Track and positioners'),
      h('label', { class: 'chk' }, h('input', { type: 'radio', name: 'ext' + st.id, checked: st.ext.mode !== 'set', onchange: () => edit(() => { st.ext.mode = 'hold'; }) }), 'Keep them where the operator parked them'),
      h('label', { class: 'chk' }, h('input', { type: 'radio', name: 'ext' + st.id, checked: st.ext.mode === 'set', onchange: () => edit(() => { st.ext.mode = 'set'; }) }), 'Drive them to these values, with the arm at home'));
    if (st.ext.mode !== 'set') {
      const skip = new Set(st.ext.ignore || []);
      out.push(h('p', { class: 'muted', style: 'margin:6px 0 2px' }, 'Wait if one of these is not where it was when the corners were touched. Untick a positioner that does not hold this part.'),
        ...Array.from({ length: next }, (_, k) => { const e = S.cell.ext[k] || { name: 'Axis ' + (7 + k) }; return check(`JT${7 + k} ${e.name}`, !skip.has(7 + k), (v) => edit(() => { if (v) skip.delete(7 + k); else skip.add(7 + k); st.ext.ignore = [...skip].sort(); })); }));
    }
    if (st.ext.mode === 'set') for (let k = 0; k < next; k++) { const e = S.cell.ext[k] || { jt: 7 + k, name: 'Axis ' + (7 + k), unit: '' }; out.push(field(`JT${7 + k} ${e.name}`, numIn(st.ext.values[k] ?? 0, (v) => edit(() => { st.ext.values[k] = v; }), { step: 'any' }), e.unit)); }
  }
  if (setups().length > 1) out.push(h('div', { class: 'row', style: 'margin-top:14px' }, btn('Delete this setup', () => edit(() => { S.job.setups = setups().filter((x) => x !== st); S.sel = null; }), 'small danger')));
  return out;
}

// ---- checks ----------------------------------------------------------------------------------------
function renderChecks() {
  const box = $('#checks');
  if (!S.plan) { box.replaceChildren(h('h2', {}, 'Checks'), h('p', { class: 'muted' }, S.job ? 'Planning' : 'Reach, joint limits, clearance and the AS file are checked as you work.')); return; }
  const iss = [...S.plan.issues].sort((a, b) => ['error', 'warn', 'info'].indexOf(a.level) - ['error', 'warn', 'info'].indexOf(b.level));
  const v = S.plan.verify;
  const name = (w) => { const f = findOp(w); const st = setups().find((s) => s.id === w); return f ? f.op.name : st ? st.name : ''; };
  const n = (l) => iss.filter((i) => i.level === l).length;
  const rows = [];
  if (S.plan.asError && iss.every((i) => i.level !== 'error') && n('info') === 0) rows.push(h('div', { class: 'iss warn flat' }, h('div', {}, S.plan.asError)));
  if (v && v.ok) rows.push(h('div', { class: 'iss good flat' }, h('div', {}, h('b', {}, 'AS file checked. '), `It was read back and run on the robot model: the wire tip stays within ${fmt(Math.max(v.pathError, 0.001), 3)} mm of the drawing, smallest clearance ${v.gap === null ? 'more than 10 mm' : fmt(v.gap) + ' mm'}, about ${clock(v.time)} (${clock(v.arcTime)} arc).`)));
  if (v && !v.ok) for (const t of [...v.lint, ...v.errors]) rows.push(h('div', { class: 'iss error flat' }, h('div', {}, h('b', {}, 'AS file: '), t)));
  for (const i of iss) {
    const go = () => { if (i.where === 'cell') openCell(); else if (findOp(i.where)) { S.tab = 'steps'; select({ type: 'op', id: i.where }, true); } else if (setups().some((s) => s.id === i.where)) select({ type: 'setup', id: i.where }); };
    rows.push(h('div', { class: 'iss ' + i.level, onclick: go }, h('div', {}, name(i.where) && h('b', {}, name(i.where) + ': '), i.text,
      i.fix && i.fix.kind === 'trim' && h('div', {}, btn(`Trim ${i.fix.trim[0]} and ${i.fix.trim[1]} mm`, (e) => { e.stopPropagation(); const f = findOp(i.where); edit(() => { f.op.trim = [f.op.trim[0] + i.fix.trim[0], f.op.trim[1] + i.fix.trim[1]]; }); }, 'small')))));
  }
  box.replaceChildren(h('h2', {}, 'Checks', n('error') ? h('span', { class: 'tag', style: 'color:var(--err)' }, `${n('error')} to fix`) : null, n('warn') ? h('span', { class: 'tag warn' }, `${n('warn')} to confirm`) : null,
    h('span', { class: 'grow' }), S.plan.as ? btn(S.codeOpen ? 'Hide AS' : 'Show AS', () => openCode(!S.codeOpen), 'small') : null), ...rows);
}

// ---- AS text ------------------------------------------------------------------------------------------
function openCode(on) {
  S.codeOpen = on && !!(S.plan && S.plan.as);
  $('#code').hidden = !S.codeOpen;
  render();
}
let codeFor = null;
function renderCode() {
  const text = S.plan && S.plan.as;
  if (!text) { openCode(false); return; }
  if (codeFor === text) return;
  codeFor = text;
  const lines = text.replace(/\r/g, '').replace(/\n$/, '').split('\n');
  $('#codename').textContent = S.job.id + '.as';
  $('#codeinfo').textContent = `${lines.length} lines`;
  S.progLine = {};
  const esc = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;');
  $('#codetext').innerHTML = lines.map((l, i) => {
    const m = l.match(/^\.PROGRAM (\S+)\(/);
    if (m) S.progLine[m[1]] = i;
    let s = esc(l);
    if (/^\s*;/.test(l)) s = `<span class="c">${s}</span>`;
    else if (l.startsWith('.')) s = `<span class="p">${s}</span>`;
    else s = s.replace(/("[^"]*")/g, '<span class="s">$1</span>').replace(/^(\s*)(LWS|LWC|LWE|C1WC|C2WC|C2WE|W1SET|W2SET)\b/, '$1<span class="w">$2</span>').replace(/^(\s*)([A-Z][A-Z0-9/]+)\b/, '$1<span class="k">$2</span>');
    return `<div>${s || ' '}</div>`;
  }).join('');
}
function markLine(prog, line) {
  const base = S.progLine && S.progLine[prog];
  document.querySelectorAll('#codetext .now').forEach((x) => x.classList.remove('now'));
  if (base === undefined) return;
  const el = $('#codetext').children[base + line];
  if (el) { el.classList.add('now'); el.scrollIntoView({ block: 'nearest' }); }
}

// ---- dialogs --------------------------------------------------------------------------------------------
function dialog(title, body, foot, wide = false) {
  const d = $('#dlg');
  d.classList.toggle('wide', wide);
  fill(d, h('div', { class: 'dh' }, h('h2', {}, title), btn('Close', () => d.close(), 'ghost')), h('div', { class: 'db' }, body), foot ? h('div', { class: 'df' }, foot) : null);
  if (!d.open) d.showModal();
  return d;
}

const exportAS = safe(async () => {
  const errs = S.plan.issues.filter((i) => i.level === 'error');
  const v = S.plan.verify;
  if (errs.length || (v && !v.ok)) {
    dialog('Problems are still open', [h('p', {}, 'The program can be written for review, but it will show this list and pause before it moves.'), h('ul', {}, [...errs.map((i) => i.text), ...((v && v.errors) || [])].map((t) => h('li', {}, t)))],
      [btn('Back', () => $('#dlg').close()), btn('Write it anyway', () => { $('#dlg').close(); doExport(true); }, 'primary')]);
    return;
  }
  await doExport(false);
});
const doExport = safe(async (force) => {
  const r = await api('export', { job: S.job, force }, 'Writing');
  S.exported = r.path;
  S.jobNames = [...new Set([...(S.jobNames || []), r.name.replace(/\.as$/, '')])];
  const blob = new Blob([r.as], { type: 'text/plain' });
  const a = h('a', { href: URL.createObjectURL(blob), download: r.name });
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 4000);
  render();
  robotSteps(r);
});
function robotSteps(r) {
  const j = S.job.id;
  const names = [...r.as.matchAll(/^\.PROGRAM (\S+)\(/gm)].map((m) => m[1]);
  const used = setups().map((s, i) => [s, i + 1]).filter(([s]) => s.ops.length);
  const touched = used.filter(([s]) => s.frame.mode !== 'reuse');
  const c = (t) => h('code', {}, t);
  const pr = S.cell.process, off = names.includes(`${j}.off`);
  const stand = (s) => (s.ext.mode === 'set' ? `with ${s.ext.values.slice(0, S.cell.robot.axes - 6).map((v, k) => `JT${7 + k} at ${v}`).join(', ')}` : 'after parking the track and positioner');
  dialog(`${r.name} is written`, [
    h('p', {}, 'Saved as ', c(r.path), ' and downloaded by the browser.'),
    h('ol', { class: 'todo' },
      h('li', {}, 'Loaded an older version before? Delete its programs first: ', c('DELETE/P ' + names.join(',')), h('br'), h('b', {}, 'Never use DELETE without /P.'), ' It also erases the taught corners.'),
      h('li', {}, 'Load it: ', c(`USB_LOAD ${j}`), ' from a USB stick, or ', c(`LOAD ${j}`), ' from KRterm.'),
      h('li', {}, 'Type ', c('TOOL'), ' (ENTER at Change?) and compare with ', c(S.cell.tool.xyzoat.join(', ')), '. The program stops itself if they differ.'),
      ...used.map(([s, i]) => (s.frame.mode === 'reuse'
        ? h('li', {}, `${s.name}: no touching, it uses `, c(s.frame.var), '. Put the part against the same stops. The track and positioners must be where they were when that frame was taught.')
        : h('li', {}, `${s.name}: touch the three corners with the wire tip ${stand(s)}. Only once: the next parts in the same stops need no touching.`, h('ul', {}, ['o', 'x', 'y'].map((k) => h('li', {}, c(`HERE ${j}.${k}${i}`), ` at drawing position ${s.frame[k].map((v) => fmt(v, 1)).join(', ')}`)))))),
      touched.length ? h('li', {}, c(`EXECUTE ${j}.cal`), ' compares the corners with the drawing and sets the work frame. Type ', c(`POINT ${j}.wf${touched[0][1]}`), ' and enter those six numbers under Position, then export again if anything changed.') : '',
      h('li', {}, c(`EXECUTE ${j}.prf`), ` at 10% speed, finger on the hold button: nothing on, ${S.cell.motion.proof_offset} mm off every seam.`),
      pr.kind === 'arc' ? h('li', {}, c(`EXECUTE ${j}`), ' with WELD OFF, then weld the first part on scrap settings.')
        : off ? h('li', {}, c(`EXECUTE ${j}.off`), ` runs on the seams with output ${pr.signal_on} off. Then `, c(`EXECUTE ${j}`), ': the output comes on at every weld. ', h('b', {}, 'WELD ON/OFF on the pendant does not block an output.'))
          : h('li', {}, c(`EXECUTE ${j}`), ' runs on the seams. Nothing is switched on.')),
  ], btn('Done', () => $('#dlg').close(), 'primary'));
}

const openJobs = safe(async () => {
  const st = await api('state');
  dialog('Jobs', [
    S.job && h('div', { class: 'row' }, btn('Save this job', safe(async () => { const r = await api('job/save', { job: S.job }); toast('Saved ' + r.path); $('#dlg').close(); }), 'primary'), btn('Open a job file', () => $('#jobfile').click())),
    !S.job && btn('Open a job file', () => $('#jobfile').click()),
    h('h3', {}, 'Saved on this computer'),
    st.jobs.length ? st.jobs.map((x) => h('div', { class: 'prow' }, h('div', {}, h('b', {}, x.name), h('span', {}, new Date(x.time * 1000).toLocaleString())), btn('Open', () => { $('#dlg').close(); openJobName(x.name); }, 'small'))) : h('p', { class: 'muted' }, 'None yet.'),
  ]);
});

function openByPath() {
  const inp = h('input', { class: 'wide', placeholder: '/folder/frame.step or C:\\folder\\frame.iam', spellcheck: false });
  dialog('Open by path', [h('p', {}, 'Use this for Inventor files on a PC with Inventor, or when a STEP file lies next to the .ipt/.iam.'), inp],
    [btn('Open', () => { $('#dlg').close(); openPath(inp.value); }, 'primary')]);
  inp.addEventListener('keydown', (e) => { if (e.key === 'Enter') { $('#dlg').close(); openPath(inp.value); } });
  inp.focus();
}

// ---- cell settings -----------------------------------------------------------------------------------------
function openCell(tab = 'Robot') {
  const c = clone(S.cell);
  const num = (o, k, step = 'any') => h('input', { type: 'number', step, value: o[k], onchange: (e) => { o[k] = +e.target.value; } });
  const chk = (o, k, label) => check(label, o[k], (v) => { o[k] = v; });
  const six = (arr, labels) => pasteRow(h('div', { class: 'six' }, labels.map((t) => h('label', {}, t)), arr.map((v, i) => h('input', { type: 'number', step: 'any', value: v, onchange: (e) => { arr[i] = +e.target.value; } }))), (x) => x.forEach((v, i) => { arr[i] = v; }));
  const pages = {
    Robot: () => [
      field('Robot', h('input', { type: 'text', value: c.robot.model, disabled: true })),
      field('Axes on the controller (ID command)', num(c.robot, 'axes', 1)),
      h('p', { class: 'muted' }, 'Photos show a track and two positioners with their own servos, so 9 is assumed. Type ID on the controller to be sure.'),
      h('h3', {}, 'Home pose, JT1 to JT6'), six(c.robot.home, ['JT1', 'JT2', 'JT3', 'JT4', 'JT5', 'JT6']),
      h('p', { class: 'muted' }, 'Every program starts and ends here. Choose a pose that is clear of both positioners.'),
      c.robot.limits ? h('h3', {}, 'Joint limits') : '', ...(c.robot.limits ? [
        h('p', { class: 'muted' }, 'The BA006L manual\u2019s range. The integrator may have set narrower limits, for example for the torch cable. Type ULIMIT and LLIMIT on the controller (ENTER at Change?) and copy the Current rows.'),
        h('div', { class: 'f' }, h('label', {}, 'Upper (ULIMIT)')), six(c.robot.limits.hi, ['JT1', 'JT2', 'JT3', 'JT4', 'JT5', 'JT6']),
        h('div', { class: 'f' }, h('label', {}, 'Lower (LLIMIT)')), six(c.robot.limits.lo, ['JT1', 'JT2', 'JT3', 'JT4', 'JT5', 'JT6']),
        chk(c.robot.limits, 'confirmed', 'These are the controller\u2019s limits')] : []),
      field('Floor or table, base Z (blank = not checked)', h('input', { type: 'number', step: 'any', value: c.robot.floor_z ?? '', onchange: (e) => { c.robot.floor_z = e.target.value === '' ? null : +e.target.value; } }), 'mm'),
      field('Keep away from joint limits by', num(c.robot, 'limit_margin'), 'deg'), field('Smallest |JT5| while welding', num(c.robot, 'wrist_min'), 'deg'),
      c.robot.axes > 6 ? h('h3', {}, 'External axes') : '', ...c.ext.slice(0, Math.max(0, c.robot.axes - 6)).map((e) => h('div', { class: 'f' }, h('label', {}, 'JT' + e.jt), h('div', { class: 'in' }, h('input', { type: 'text', value: e.name, onchange: (x) => { e.name = x.target.value; } }), h('select', { onchange: (x) => { e.unit = x.target.value; } }, ['mm', 'deg'].map((u) => h('option', { selected: e.unit === u }, u)))))),
    ],
    'WHERE test': () => wherePage(c),
    'TOOL and torch': () => [
      h('h3', {}, 'TOOL as the controller shows it (monitor command TOOL)'), six(c.tool.xyzoat, ['X', 'Y', 'Z', 'O', 'A', 'T']),
      chk(c.tool, 'confirmed', 'These are the controller\u2019s values for the wire tip, with +Z along the wire'),
      h('p', { class: 'muted' }, 'The starting values come from the torch body in your sensor-arm model (tip 544.9 mm out, 35.9 mm off axis, 21.8 degree neck). How it is turned on the flange is a guess.'),
      field('Stop if TOOL differs by more than', num(c.tool, 'tol'), 'mm'),
      h('h3', {}, 'Torch shape for clearance'), field('Stick-out', num(c.torch, 'stickout'), 'mm'), field('Nozzle radius', num(c.torch, 'nozzle_r'), 'mm'), field('Nozzle length', num(c.torch, 'nozzle_len'), 'mm'),
      field('Smallest gap to the work', num(c.torch, 'clearance'), 'mm'), field('Torch may lean by itself up to', num(c.torch, 'max_tilt'), 'deg'),
      ...c.torch.body.map((b) => h('div', {}, check(`${b.name} (radius ${b.r} mm)`, b.on !== false, (v) => { b.on = v; }))),
      c.torch.sensor ? check('Sensor arm fitted (Gocator lifted, shape from Fusion Output v4 to v6)', c.torch.sensor.on, (v) => { c.torch.sensor.on = v; }) : '',
      chk(c.torch, 'arm', 'Also keep the forearm and wrist clear of the work'), chk(c.torch, 'own', 'Keep torch and sensor clear of the robot\u2019s own arm'),
    ],
    Motion: () => [['joint_pct', 'Air moves, share of top joint speed', '%'], ['air_mm_s', 'Straight air moves', 'mm/s'], ['approach_mm_s', 'Approach and retract', 'mm/s'], ['approach', 'Approach distance', 'mm'], ['near', 'Slow point before the seam', 'mm'], ['retract', 'Retract distance', 'mm'], ['air_accuracy', 'Corner rounding in the air', 'mm'], ['proof_offset', 'Proof run distance from the seam', 'mm'], ['corner_blend', 'Turn the torch at corners over', 'mm']].map(([k, t, u]) => field(t, num(c.motion, k), u)),
    Process: () => [
      h('div', { class: 'f' }, h('label', {}, 'Welding'), h('select', { onchange: (e) => { c.process.kind = e.target.value; } }, [['arc', 'Arc: LWS, LWC, LWE'], ['signal', 'Output signal (laser, other)'], ['path', 'Motion only']].map(([v, t]) => h('option', { value: v, selected: c.process.kind === v }, t)))),
      chk(c.process, 'circular', 'Use circular weld moves (C1WC, C2WC)'), chk(c.process, 'crater', 'Fill craters'),
      h('div', { class: 'f' }, h('label', {}, 'Arc at program start'), h('select', { onchange: (e) => { c.process.arc_at_start = e.target.value; } }, [['pendant', 'WELD key on the pendant decides'], ['off', 'Program switches ARC OFF']].map(([v, t]) => h('option', { value: v, selected: c.process.arc_at_start === v }, t)))),
      field('Output for signal welding', num(c.process, 'signal_on', 1)), field('Stand still after switching on', num(c.process, 'signal_wait'), 's'), field('Stand still after switching off', num(c.process, 'signal_after'), 's'),
      h('p', { class: 'muted' }, 'The output goes off when the program stops (RUNMASK) and stays off in the proof runs. WELD ON/OFF on the pendant does not block it. A laser also needs its own interlocks.'),
      field('Sensor arm output (0 = none)', num(c.process, 'sensor_signal', 1)), h('p', { class: 'muted' }, 'When set, the program switches this output off first and waits 1.5 s, so the Gocator is lifted before anything moves. The Arduino only follows the robot with USE_ROBOT_INPUT 1, and nothing tells the robot that the arm really is up.'),
      field('Taught corners may differ by', num(c.process, 'frame_tol'), 'mm'),
    ],
    Schedules: () => [h('p', { class: 'muted' }, 'Ranges follow W1SET and W2SET in the arc welding manual. These are starting values: prove them on scrap.'), h('div', { class: 'scroll' }, h('table', { class: 'sched' },
      h('thead', {}, h('tr', {}, ['No', 'Name', 'cm/min', 'A', 'V', 'Weave mm', 'Hz', 'Crater s', 'A', 'V', 'Work', 'Travel', 'Proven', ''].map((t) => h('th', {}, t)))),
      h('tbody', {}, c.schedules.map((s, i) => h('tr', {}, ['no', 'name', 'speed', 'amps', 'volts', 'weave_mm', 'weave_hz', 'crater_s', 'crater_a', 'crater_v', 'work', 'travel'].map((k) => h('td', {}, k === 'name' ? h('input', { type: 'text', value: s[k], onchange: (e) => { s[k] = e.target.value; } }) : num(s, k))),
        h('td', {}, h('input', { type: 'checkbox', checked: s.qualified, onchange: (e) => { s.qualified = e.target.checked; } })), h('td', {}, c.schedules.length > 1 ? btn('x', () => { c.schedules.splice(i, 1); show('Schedules'); }, 'ghost small') : '')))))),
    btn('Add schedule', () => { const n = Math.max(0, ...c.schedules.map((s) => s.no)) + 1; c.schedules.push({ ...c.schedules[c.schedules.length - 1], no: n, name: 'Schedule ' + n, qualified: false }); show('Schedules'); }, 'small')],
  };
  const show = (t) => {
    dialog('Cell settings', [h('div', { class: 'dtabs' }, Object.keys(pages).map((p) => btn(p, () => show(p), 'small' + (p === t ? ' on' : '')))), ...[pages[t]()].flat()],
      [btn('Cancel', () => $('#dlg').close()), btn('Save', safe(async () => {
        document.activeElement && document.activeElement.blur();
        const r = await api('cell', { cell: c });
        S.cell = r.cell;
        applyCell();
        $('#dlg').close();
        planSoon(10);
        render();
      }), 'primary')], t === 'Schedules');
  };
  show(pages[tab] ? tab : 'Robot');
}
function wherePage(c) {
  const jt = [0, 0, 0, 0, 0, 0], xyz = [0, 0, 0, 0, 0, 0];
  const six = (arr, labels) => pasteRow(h('div', { class: 'six' }, labels.map((t) => h('label', {}, t)), arr.map((v, i) => h('input', { type: 'number', step: 'any', value: '', onchange: (e) => { arr[i] = +e.target.value; } }))), (x) => x.forEach((v, i) => { arr[i] = v; }));
  const out = h('div');
  return [h('p', {}, 'Jog the arm to any bent pose, type WHERE on the controller and copy both lines. This confirms joint directions, arm lengths and where the base origin is.'),
    h('h3', {}, 'JT1 to JT6'), six(jt, ['JT1', 'JT2', 'JT3', 'JT4', 'JT5', 'JT6']), h('h3', {}, 'X Y Z O A T'), six(xyz, ['X', 'Y', 'Z', 'O', 'A', 'T']),
    h('p', { class: 'muted' }, 'The TOOL values entered on the next page must be the ones active on the controller.'),
    btn('Compare', safe(async () => {
      const r = await api('where', { jt, xyzoat: xyz, tool: c.tool.xyzoat });
      const b = r.best;
      fill(out, h('div', { class: 'banner ' + (r.ok ? 'ok' : 'err') }, r.ok ? `The model matches: ${fmt(b.mm, 2)} mm and ${fmt(b.deg, 2)}\u00b0 off. Base origin is at the ${b.base}.` : `No match: ${fmt(b.mm, 1)} mm and ${fmt(b.deg, 1)}\u00b0 off (dX ${fmt(b.xyz[0], 1)}, dY ${fmt(b.xyz[1], 1)}, dZ ${fmt(b.xyz[2], 1)}). Check the numbers and TOOL. If they are right, do not use the reach results.`));
      c.robot.model_checked = r.ok;
      if (r.ok) c.robot.base_z0 = b.base_z0;
    }), 'primary'), out];
}
function applyCell() {
  viewer.robot.setBase(S.cell.robot.base_z0);
  viewer.robot.setTorch(S.cell.torch, poseMatrix(S.cell.tool.xyzoat));
  viewer.dirty = true;
}

// ---- start -----------------------------------------------------------------------------------------------------
async function start() {
  S.show = { robot: true, joints: true, air: true };
  viewer = new Viewer($('#canvas'), { hover: onHover, click: onClick, label: (l) => select({ type: 'op', id: l.id }) });
  viewer.tick = tick;
  window.cad2as = { S, viewer, select, showTime, play };
  const st = await api('state');
  S.cell = st.cell;
  S.jobNames = st.jobs.map((x) => x.name.replace(/\.job\.json$/, ''));
  S.ranges = st.ranges;
  applyCell();
  fill($('#empty-more'),
    ...(st.samples.length ? ['Samples: ', ...st.samples.map((n) => btn(n.replace(/\.(step|stp)$/i, '').replace(/_/g, ' '), () => openSample(n), 'small'))] : []),
    ...(st.jobs.length ? [h('div', { style: 'margin-top:8px' }, 'Saved jobs: ', ...st.jobs.slice(-5).map((x) => btn(x.name.replace('.job.json', ''), () => openJobName(x.name), 'small')))] : []),
    h('p', { style: 'margin:12px 0 0' }, st.inventor.inventor ? 'Autodesk Inventor was found: .ipt and .iam files are converted automatically. Open assemblies by path.' : 'Inventor is not installed here, so export the part or assembly as STEP first (Inventor: File > Export > CAD Format. Fusion opens .ipt and .iam too).'));
  render();
  viewer.view('cell');

  $('#btn-open').onclick = $('#empty-open').onclick = () => $('#file').click();
  $('#empty-path').onclick = openByPath;
  $('#btn-jobs').onclick = openJobs;
  $('#btn-cell').onclick = () => openCell();
  $('#btn-export').onclick = exportAS;
  $('#file').onchange = (e) => { if (e.target.files[0]) uploadFile(e.target.files[0]); e.target.value = ''; };
  $('#jobfile').onchange = (e) => { if (e.target.files[0]) { $('#dlg').close(); openJobFile(e.target.files[0]); } e.target.value = ''; };
  document.querySelectorAll('.tabs button').forEach((b) => { b.onclick = () => { S.tab = b.dataset.tab; render(); }; });
  document.querySelectorAll('#modes button').forEach((b) => { b.onclick = () => setMode(b.dataset.mode); });
  document.querySelectorAll('#views button').forEach((b) => { b.onclick = () => viewer.view(b.dataset.view); });
  document.querySelectorAll('#shows button').forEach((b) => { b.onclick = () => { const k = b.dataset.show; S.show[k] = !S.show[k]; b.classList.toggle('on', S.show[k]); drawScene(); }; });
  $('#jobid').onchange = (e) => { const v = e.target.value.toLowerCase().replace(/[^a-z0-9]/g, '').replace(/^[^a-z]+/, '').slice(0, 6); if (v) edit(() => { S.job.id = v; }); e.target.value = S.job.id; };
  $('#jobtitle').onchange = (e) => edit(() => { S.job.title = e.target.value; });
  $('#play').onclick = () => play(!S.playing);
  $('#scrub').oninput = (e) => { if (S.run) { play(false); showTime(S.run.end * e.target.value / 1000); } };
  $('#code-close').onclick = () => openCode(false);
  $('#code-copy').onclick = safe(async () => { await navigator.clipboard.writeText(S.plan.as); toast('Copied'); });
  document.addEventListener('dragover', (e) => { if (e.dataTransfer.types.includes('Files')) { e.preventDefault(); $('#empty').classList.add('drop'); } });
  document.addEventListener('dragleave', (e) => { if (!e.relatedTarget) $('#empty').classList.remove('drop'); });
  document.addEventListener('drop', (e) => { $('#empty').classList.remove('drop'); const f = e.dataTransfer.files[0]; if (f) { e.preventDefault(); uploadFile(f); } });
  document.addEventListener('keydown', (e) => {
    if (e.target.matches('input, textarea, select') || $('#dlg').open) return;
    const k = e.key.toLowerCase();
    if ((e.metaKey || e.ctrlKey) && k === 'z') { e.preventDefault(); undo(e.shiftKey ? 1 : -1); } else if (e.metaKey || e.ctrlKey || e.altKey) return;
    else if (k === 'escape') { if (S.mode !== 'select') setMode('select'); else select(null); } else if (!S.model) return;
    else if (k === 'w') setMode('weld');
    else if (k === 'p') setMode('via');
    else if (k === 'c') setMode('corner');
    else if (k === 'enter' && S.mode === 'weld') addPicked();
    else if (k === ' ') { e.preventDefault(); play(!S.playing); } else if ((k === 'delete' || k === 'backspace') && S.sel && S.sel.type === 'op') removeOp(S.sel.id);
  });
}
start().catch((e) => toast(e.message, true, 60000));
