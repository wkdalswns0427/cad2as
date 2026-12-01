// 3D view: part, joints, welds, waypoints, reference corners, robot.
// World coordinates are the robot's AS base frame in millimetres (Z up).
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { Robot } from './robot.js';

export const COLORS = {
  Fillet: 0x0f8f86, 'Acute fillet': 0x0f8f86, 'Open fillet': 0x0f8f86, Butt: 0x2667c9, 'Outside corner': 0x8a4fc4, Edge: 0x66707c,
  weld: 0xe8590c, weldSel: 0xffc21a, weldOff: 0x9aa4ae, weldBad: 0xd02c2c, air: 0x5b7fb5, hover: 0x111827, pend: 0xffc21a,
};

export const f32 = (s) => new Float32Array(Uint8Array.from(atob(s), (c) => c.charCodeAt(0)).buffer);
const u32 = (s) => new Uint32Array(Uint8Array.from(atob(s), (c) => c.charCodeAt(0)).buffer);
const V = (a) => new THREE.Vector3(a[0], a[1], a[2]);
export const matrix = (M) => new THREE.Matrix4().set(...M[0], ...M[1], ...M[2], ...M[3]);

export class Viewer {
  constructor(host, on) {
    this.host = host;
    this.on = on;
    this.mode = 'select';
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    host.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(38, 1, 5, 40000);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(2300, -1500, 2100);
    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbit.enableDamping = true;
    this.orbit.dampingFactor = 0.14;
    this.orbit.zoomToCursor = true;
    this.orbit.target.set(0, 1000, 200);
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0xaab4bf, 1.7));
    const sun = new THREE.DirectionalLight(0xffffff, 1.5);
    sun.position.set(1500, -2200, 4200);
    const fill = new THREE.DirectionalLight(0xdfe9ff, 0.55);
    fill.position.set(-2500, 2600, 1200);
    this.scene.add(sun, fill);
    const grid = new THREE.GridHelper(6000, 24, 0xb4bec8, 0xd3dae1);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -2;
    this.grid = grid;
    this.scene.add(grid);

    this.robot = new Robot();
    this.scene.add(this.robot.root);
    this.part = new THREE.Group();
    this.part.matrixAutoUpdate = false;
    this.scene.add(this.part);
    this.layer = {};
    for (const n of ['solids', 'joints', 'welds', 'marks', 'hover', 'pend', 'frame']) {
      this.layer[n] = new THREE.Group();
      this.part.add(this.layer[n]);
    }
    this.air = new THREE.Group();
    this.scene.add(this.air);
    this.labels = [];
    this.labelHost = document.createElement('div');
    this.labelHost.className = 'labels';
    host.appendChild(this.labelHost);

    this.gizmo = new TransformControls(this.camera, this.renderer.domElement);
    this.gizmo.setSize(0.75);
    this.gizmoTarget = new THREE.Object3D();
    this.scene.add(this.gizmoTarget);
    this.scene.add(this.gizmo.getHelper());
    this.gizmo.addEventListener('dragging-changed', (e) => {
      this.orbit.enabled = !e.value;
      if (!e.value && this.gizmoDone) {
        const p = this.gizmoTarget.position.clone().applyMatrix4(this.partInv());
        this.gizmoDone(p.toArray());
      }
    });
    this.ray = new THREE.Raycaster();
    this.segs = { edges: null, welds: null, joints: null };
    this._events();
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    this.dirty = true;
    this.orbit.addEventListener('change', () => { this.dirty = true; });
    this.gizmo.addEventListener('change', () => { this.dirty = true; });
    const loop = () => {
      requestAnimationFrame(loop);
      this.orbit.update();
      if (this.tick) this.tick();
      if (this.dirty) { this.dirty = false; this._scaleMarks(); this.renderer.render(this.scene, this.camera); this._placeLabels(); }
    };
    loop();
  }

  // dots and arrows keep the same size on screen
  _scaleMarks() {
    const p = new THREE.Vector3(), k = Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2)) * 2 / Math.max(200, this.host.clientHeight);
    for (const g of [this.layer.marks, this.layer.frame, this.layer.welds, this.layer.hover]) {
      for (const o of g.children) {
        if (!o.userData.px) continue;
        o.scale.setScalar(p.setFromMatrixPosition(o.matrixWorld).distanceTo(this.camera.position) * k * o.userData.px);
      }
    }
  }

  dot(px, pos, color, through) {
    const s = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 14), new THREE.MeshBasicMaterial({ color, depthTest: !through }));
    s.position.set(...pos);
    s.userData.px = px;
    if (through) s.renderOrder = 8;
    return s;
  }

  resize() {
    const w = this.host.clientWidth || 1, h = this.host.clientHeight || 1;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.scene.traverse((o) => { if (o.material && o.material.isLineMaterial) o.material.resolution.set(w, h); });
    this.dirty = true;
  }

  partInv() { return this.part.matrix.clone().invert(); }

  // ---- fat lines -------------------------------------------------------------
  lines(pairs, color, width, o = {}) {
    const g = new LineSegmentsGeometry();
    g.setPositions(pairs);
    const m = new LineMaterial({ color, linewidth: width, transparent: true, opacity: o.opacity ?? 1, dashed: !!o.dash,
      dashSize: o.dash || 1, gapSize: o.gap || o.dash || 1, depthTest: o.through ? false : true });
    m.resolution.set(this.host.clientWidth || 1, this.host.clientHeight || 1);
    if (!o.through) { m.polygonOffset = true; m.polygonOffsetFactor = -2; m.polygonOffsetUnits = -2; }
    const l = new LineSegments2(g, m);
    if (o.dash) l.computeLineDistances();
    l.renderOrder = o.order ?? 2;
    return l;
  }

  static pairs(pts) {
    const out = [];
    for (let i = 0; i + 1 < pts.length; i++) out.push(...pts[i], ...pts[i + 1]);
    return out;
  }

  _clear(group) {
    group.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material && !o.material.shared) o.material.dispose(); });
    group.clear();
  }

  // ---- drawing -----------------------------------------------------------------
  setModel(m) {
    for (const k of Object.keys(this.layer)) this._clear(this.layer[k]);
    this.model = m;
    this.meshes = [];
    const e = m.edges, pts = f32(e.pts);
    const pos = [], own = [];
    for (let i = 0; i < e.id.length; i++) {
      for (let k = e.off[i]; k + 1 < e.off[i + 1]; k++) {
        pos.push(pts[3 * k], pts[3 * k + 1], pts[3 * k + 2], pts[3 * k + 3], pts[3 * k + 4], pts[3 * k + 5]);
        own.push(i);
      }
    }
    this.edgePts = pts;
    this.edgeIndex = new Map(e.id.map((id, i) => [id, i]));
    this.segs.edges = { pos: new Float32Array(pos), own };
    this.verts = [];
    const seen = new Set();
    const addV = (p) => {
      const key = p.map((x) => x.toFixed(2)).join(',');
      if (!seen.has(key)) { seen.add(key); this.verts.push(p); }
    };
    for (let i = 0; i < e.id.length; i++) {
      const a = e.off[i], b = e.off[i + 1] - 1;
      addV([pts[3 * a], pts[3 * a + 1], pts[3 * a + 2]]);
      addV([pts[3 * b], pts[3 * b + 1], pts[3 * b + 2]]);
    }
    m.centres.forEach(addV);
    const palette = [0xb7c0ca, 0xa9b6c4, 0xc3c9cf, 0xb0bcc0, 0xc4c2bb, 0xadb9b3];
    for (const s of m.solids) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(f32(s.pos), 3));
      g.setAttribute('normal', new THREE.BufferAttribute(f32(s.nor), 3));
      g.setIndex(new THREE.BufferAttribute(u32(s.idx), 1));
      const base = s.color ? new THREE.Color().setRGB(...s.color, THREE.SRGBColorSpace) : new THREE.Color(palette[s.id % palette.length]);
      const mesh = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: base, roughness: 0.78, metalness: 0.05, side: THREE.DoubleSide,
        polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }));
      mesh.userData.solid = s.id;
      const idx = e.solid.map((x, i) => (x === s.id ? i : -1)).filter((i) => i >= 0);
      const lp = [];
      for (const i of idx) for (let k = e.off[i]; k + 1 < e.off[i + 1]; k++) lp.push(...pts.subarray(3 * k, 3 * k + 6));
      const lg = new THREE.BufferGeometry();
      lg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(lp), 3));
      const line = new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: 0x4a545f, transparent: true, opacity: 0.75 }));
      mesh.add(line);
      this.layer.solids.add(mesh);
      this.meshes.push(mesh);
    }
    this.dirty = true;
  }

  setRoles(roles, hidden) {
    for (const mesh of this.meshes || []) {
      const s = this.model.solids[mesh.userData.solid];
      const r = roles[s.name] || 'part';
      mesh.visible = !hidden.has(s.id) && r !== 'ignore';
      mesh.material.transparent = r === 'fixture';
      mesh.material.opacity = r === 'fixture' ? 0.45 : 1;
    }
    this.dirty = true;
  }

  setPlacement(M) {
    this.part.matrix.copy(matrix(M));
    this.part.updateMatrixWorld(true);
    this.dirty = true;
  }

  edgePolyline(id) {
    const i = this.edgeIndex.get(id), e = this.model.edges;
    if (i === undefined) return [];
    const out = [];
    for (let k = e.off[i]; k < e.off[i + 1]; k++) out.push(Array.from(this.edgePts.subarray(3 * k, 3 * k + 3)));
    return out;
  }

  _edgeLines(ids) {
    const p = [];
    for (const id of ids) p.push(...Viewer.pairs(this.edgePolyline(id)));
    return p;
  }

  setHoverEdge(id) {
    this._clear(this.layer.hover);
    if (id !== null && id !== undefined) this.layer.hover.add(this.lines(this._edgeLines([id]), COLORS.hover, 4, { through: true, order: 6, opacity: 0.85 }));
    this.dirty = true;
  }

  setHoverLine(poly, color = COLORS.hover) {
    this._clear(this.layer.hover);
    if (poly) this.layer.hover.add(this.lines(Viewer.pairs(poly), color, 6, { through: true, order: 6, opacity: 0.8 }));
    this.dirty = true;
  }

  setPending(ids) {
    this._clear(this.layer.pend);
    if (ids.length) this.layer.pend.add(this.lines(this._edgeLines(ids), COLORS.pend, 6, { through: true, order: 5 }));
    this.dirty = true;
  }

  setJoints(list) {
    this._clear(this.layer.joints);
    const by = {}, pos = [], own = [];
    for (const j of list) {
      const p = Viewer.pairs(j.poly);
      (by[j.kind] = by[j.kind] || []).push(...p);
      for (let k = 0; k < p.length; k += 6) { pos.push(...p.slice(k, k + 6)); own.push(j.id); }
    }
    for (const [k, p] of Object.entries(by)) this.layer.joints.add(this.lines(p, COLORS[k] ?? COLORS.Edge, 2.6, { opacity: 0.9, order: 3 }));
    this.segs.joints = { pos: new Float32Array(pos), own };
    this.dirty = true;
  }

  // welds: [{id, n, paths, state, mid}]
  setWelds(list, selected) {
    this._clear(this.layer.welds);
    this.labels = this.labels.filter((l) => l.kind !== 'weld');
    const pos = [], own = [];
    for (const w of list) {
      const p = [];
      for (const path of w.paths) p.push(...Viewer.pairs(path));
      if (!p.length) continue;
      const sel = w.id === selected;
      const col = w.state === 'off' ? COLORS.weldOff : w.state === 'error' ? COLORS.weldBad : COLORS.weld;
      if (sel) this.layer.welds.add(this.lines(p, COLORS.weldSel, 11, { order: 3, opacity: 0.9 }));
      this.layer.welds.add(this.lines(p, col, 5, { order: 4 }));
      for (let k = 0; k < p.length; k += 6) { pos.push(...p.slice(k, k + 6)); own.push(w.id); }
      const path = w.paths[0], a = path[Math.floor((path.length - 1) / 2)], b = path[path.length - 1];
      if (sel && w.keys && w.keys.length) this._torchTicks(w);
      this.labels.push({ kind: 'weld', at: a, text: String(w.n), cls: 'lw ' + w.state + (sel ? ' sel' : ''), id: w.id, part: true });
      this._arrow(path, col);
    }
    this.segs.welds = { pos: new Float32Array(pos), own };
    this._syncLabels();
    this.dirty = true;
  }

  _arrow(path, color) {
    if (path.length < 2) return;
    const b = V(path[path.length - 1]), a = V(path[path.length - 2]);
    const d = b.clone().sub(a).normalize();
    const cone = new THREE.Mesh(new THREE.ConeGeometry(0.42, 1.3, 14), new THREE.MeshBasicMaterial({ color }));
    cone.userData.px = 11;
    cone.position.copy(b);
    cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d);
    this.layer.welds.add(cone);
  }

  _torchTicks(w) {
    const p = [];
    for (const k of w.keys) p.push(...k.p, k.p[0] - 70 * k.w[0], k.p[1] - 70 * k.w[1], k.p[2] - 70 * k.w[2]);
    this.layer.welds.add(this.lines(p, 0x334155, 2, { order: 4, opacity: 0.8 }));
  }

  // waypoints and reference corners
  setMarks(vias, selected, frame) {
    this._clear(this.layer.marks);
    this._clear(this.layer.frame);
    this.labels = this.labels.filter((l) => l.kind === 'weld');
    for (const v of vias) {
      const sel = v.id === selected;
      const s = this.dot(sel ? 8 : 6.5, v.pos, v.bad ? COLORS.weldBad : 0x1d4ed8, false);
      s.userData.via = v.id;
      this.layer.marks.add(s);
      this.labels.push({ kind: 'via', at: v.pos, text: v.name, cls: 'lv' + (sel ? ' sel' : ''), id: v.id, part: true });
    }
    if (frame) {
      const c = { o: 0x111827, x: 0xd02c2c, y: 0x15803d };
      for (const k of ['o', 'x', 'y']) {
        if (!frame[k]) continue;
        this.layer.frame.add(this.dot(5, frame[k], c[k], true));
        this.labels.push({ kind: 'frame', at: frame[k], text: k.toUpperCase(), cls: 'lf ' + k, part: true });
      }
      if (frame.o && frame.x) this.layer.frame.add(this.lines([...frame.o, ...frame.x], c.x, 1.6, { through: true, opacity: 0.55, dash: 12, order: 7 }));
      if (frame.o && frame.y) this.layer.frame.add(this.lines([...frame.o, ...frame.y], c.y, 1.6, { through: true, opacity: 0.55, dash: 12, order: 7 }));
    }
    this._syncLabels();
    this.dirty = true;
  }

  setAir(runs) {
    this._clear(this.air);
    const p = [];
    for (const r of runs) p.push(...Viewer.pairs(r));
    if (p.length) this.air.add(this.lines(p, COLORS.air, 1.6, { dash: 16, gap: 10, opacity: 0.8, order: 1 }));
    this.dirty = true;
  }

  setGizmo(pos, done) {
    if (!pos) { this.gizmo.detach(); this.gizmoDone = null; this.dirty = true; return; }
    this.gizmoTarget.position.set(...pos).applyMatrix4(this.part.matrix);
    this.gizmo.attach(this.gizmoTarget);
    this.gizmoDone = done;
    this.dirty = true;
  }

  // ---- labels ----------------------------------------------------------------
  _syncLabels() {
    this.labelHost.replaceChildren(...this.labels.map((l) => {
      const d = document.createElement('div');
      d.className = 'lab ' + l.cls;
      d.textContent = l.text;
      if (l.id) d.addEventListener('click', () => this.on.label && this.on.label(l));
      l.el = d;
      return d;
    }));
    this.showLabels(this.labelsOn !== false);
  }

  showLabels(v) { this.labelsOn = v; this.labelHost.style.display = v ? '' : 'none'; this.dirty = true; }

  _placeLabels() {
    const w = this.host.clientWidth, h = this.host.clientHeight, p = new THREE.Vector3();
    const taken = [];
    for (const l of this.labels) {
      p.set(...l.at).applyMatrix4(this.part.matrix).project(this.camera);
      const vis = p.z < 1 && Math.abs(p.x) < 1.05 && Math.abs(p.y) < 1.05;
      l.el.style.display = vis ? '' : 'none';
      if (!vis) continue;
      let x = (p.x + 1) / 2 * w, y = (1 - p.y) / 2 * h;
      let n = 0;
      while (n++ < 6 && taken.some(([a, b]) => Math.abs(a - x) < 22 && Math.abs(b - y) < 18)) y -= 18;
      taken.push([x, y]);
      l.el.style.transform = `translate(${Math.round(x)}px, ${Math.round(y)}px)`;
    }
  }

  // ---- picking -----------------------------------------------------------------
  _events() {
    const el = this.renderer.domElement;
    let down = null, pendingMove = null;
    el.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY, e.button]; });
    el.addEventListener('pointerup', (e) => {
      if (!down || down[2] !== 0 || this.gizmo.dragging) return;
      const moved = Math.hypot(e.clientX - down[0], e.clientY - down[1]);
      down = null;
      if (moved < 5) this.on.click && this.on.click(this.pick(e), e);
    });
    el.addEventListener('pointermove', (e) => {
      if (down) return;
      pendingMove = e;
      if (this._raf) return;
      this._raf = requestAnimationFrame(() => {
        this._raf = null;
        this.on.hover && this.on.hover(this.pick(pendingMove), pendingMove);
      });
    });
    el.addEventListener('pointerleave', () => { down = null; this.on.hover && this.on.hover(null); });
  }

  pick(e) {
    const r = this.renderer.domElement.getBoundingClientRect();
    const mx = e.clientX - r.left, my = e.clientY - r.top;
    const ndc = new THREE.Vector2((mx / r.width) * 2 - 1, 1 - (my / r.height) * 2);
    this.ray.setFromCamera(ndc, this.camera);
    const out = { surface: null, edge: null, weld: null, joint: null, vertex: null, via: null };
    const hit = this.meshes ? this.ray.intersectObjects(this.meshes.filter((m) => m.visible), false)[0] : null;
    const depth = hit ? hit.distance : Infinity;
    if (hit) {
      const n = hit.face.normal.clone();
      const toCam = this.ray.ray.direction.clone().transformDirection(this.partInv());
      if (n.dot(toCam) > 0) n.negate();
      out.surface = { point: hit.point.clone().applyMatrix4(this.partInv()).toArray(), normal: n.toArray(), solid: hit.object.userData.solid };
    }
    const vh = this.ray.intersectObjects(this.layer.marks.children, false)[0];
    if (vh && vh.distance < depth + 30) out.via = vh.object.userData.via;
    const M = new THREE.Matrix4().multiplyMatrices(this.camera.projectionMatrix, this.camera.matrixWorldInverse).multiply(this.part.matrix);
    const cam = this.camera.position;
    const near = (segs, px, hiddenOk) => this._nearSeg(segs, M, mx, my, r.width, r.height, px, depth, cam, hiddenOk);
    if (this.segs.welds) out.weld = near(this.segs.welds, 9, false);
    if (this.segs.joints && this.layer.joints.visible) out.joint = near(this.segs.joints, 9, false);
    if (this.segs.edges) {
      const k = near(this.segs.edges, 10, false);
      out.edge = k === null ? null : this.model.edges.id[k];
    }
    if (this.verts) out.vertex = this._nearVert(M, mx, my, r.width, r.height, depth, cam);
    return out;
  }

  _project(M, x, y, z, w, h) {
    const e = M.elements;
    const c = e[3] * x + e[7] * y + e[11] * z + e[15];
    if (c < 1) return null;
    return [((e[0] * x + e[4] * y + e[8] * z + e[12]) / c + 1) / 2 * w, (1 - (e[1] * x + e[5] * y + e[9] * z + e[13]) / c) / 2 * h, c];
  }

  _nearSeg(segs, M, mx, my, w, h, px, depth, cam, hiddenOk) {
    const p = segs.pos;
    let best = null;
    const tmp = new THREE.Vector3();
    for (let i = 0; i < segs.own.length; i++) {
      const k = 6 * i;
      const A = this._project(M, p[k], p[k + 1], p[k + 2], w, h), B = this._project(M, p[k + 3], p[k + 4], p[k + 5], w, h);
      if (!A || !B) continue;
      const dx = B[0] - A[0], dy = B[1] - A[1], l2 = dx * dx + dy * dy;
      const t = l2 > 0 ? Math.max(0, Math.min(1, ((mx - A[0]) * dx + (my - A[1]) * dy) / l2)) : 0;
      const d = Math.hypot(A[0] + t * dx - mx, A[1] + t * dy - my);
      if (d > px || (best && d >= best.d)) continue;
      const s = (t / B[2]) / ((1 - t) / A[2] + t / B[2]); // perspective-correct position on the segment
      tmp.set(p[k] + s * (p[k + 3] - p[k]), p[k + 1] + s * (p[k + 4] - p[k + 1]), p[k + 2] + s * (p[k + 5] - p[k + 2])).applyMatrix4(this.part.matrix);
      const dist = tmp.distanceTo(cam);
      if (!hiddenOk && dist > depth + Math.max(4, dist * 0.006)) continue;
      best = { d, own: segs.own[i] };
    }
    return best ? best.own : null;
  }

  _nearVert(M, mx, my, w, h, depth, cam) {
    let best = null;
    const tmp = new THREE.Vector3();
    for (const v of this.verts) {
      const A = this._project(M, v[0], v[1], v[2], w, h);
      if (!A) continue;
      const d = Math.hypot(A[0] - mx, A[1] - my);
      if (d > 16 || (best && d >= best.d)) continue;
      const dist = tmp.set(...v).applyMatrix4(this.part.matrix).distanceTo(cam);
      if (dist > depth + Math.max(5, dist * 0.008)) continue;
      best = { d, v };
    }
    return best ? best.v : null;
  }

  setHoverVertex(v) {
    this._clear(this.layer.hover);
    if (v) this.layer.hover.add(this.dot(7, v, COLORS.pend, true));
    this.dirty = true;
  }

  // ---- camera ----------------------------------------------------------------------
  view(name) {
    const box = new THREE.Box3();
    if (this.model) box.setFromPoints([V(this.model.lo), V(this.model.hi)]).applyMatrix4(this.part.matrix);
    else box.set(V([-400, 400, 0]), V([400, 1400, 600]));
    if (name === 'cell') box.union(new THREE.Box3(V([-250, -250, 0]), V([250, 250, 1300])));
    const c = box.getCenter(new THREE.Vector3()), r = Math.max(120, box.getSize(new THREE.Vector3()).length() / 2);
    const half = THREE.MathUtils.degToRad(this.camera.fov / 2);
    const fit = Math.min(half, Math.atan(Math.tan(half) * this.camera.aspect));
    const d = r / Math.sin(fit) * 1.04;
    const dir = { top: [0, -0.001, 1], front: [0, -1, 0.02], right: [1, 0, 0.02], left: [-1, 0, 0.02], back: [0, 1, 0.02] }[name] || [0.62, -0.85, 0.72];
    this.camera.position.copy(c).addScaledVector(V(dir).normalize(), d);
    this.orbit.target.copy(c);
    this.orbit.update();
    this.dirty = true;
  }

  focus(points) {
    const box = new THREE.Box3().setFromPoints(points.map(V)).applyMatrix4(this.part.matrix);
    const c = box.getCenter(new THREE.Vector3()), r = Math.max(140, box.getSize(new THREE.Vector3()).length() * 1.1);
    const dir = this.camera.position.clone().sub(this.orbit.target).normalize();
    this.orbit.target.copy(c);
    this.camera.position.copy(c).addScaledVector(dir, r / Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2)));
    this.orbit.update();
    this.dirty = true;
  }
}
