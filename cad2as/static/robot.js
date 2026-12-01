// BA006L drawn from its kinematic dimensions, driven by joint angles in degrees.
import * as THREE from 'three';

const D = { d1: 430, a1: 165, a2: 820, a3: 210, d4: 1030, d6: 115 };
const rad = (d) => d * Math.PI / 180;

const PAINT = 0xe6ebdc, DARK = 0x3a424c, STEEL = 0x8b949e;

function mat(color, o = {}) {
  return new THREE.MeshStandardMaterial({ color, roughness: 0.62, metalness: 0.08, ...o });
}

function cyl(r0, r1, a, b, m, seg = 28) {
  const A = new THREE.Vector3(...a), B = new THREE.Vector3(...b);
  const h = A.distanceTo(B) || 1;
  const g = new THREE.CylinderGeometry(r1, r0, h, seg);
  const mesh = new THREE.Mesh(g, m);
  mesh.position.copy(A).add(B).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), B.clone().sub(A).normalize());
  return mesh;
}

function ball(r, p, m) {
  const s = new THREE.Mesh(new THREE.SphereGeometry(r, 28, 20), m);
  s.position.set(...p);
  return s;
}

export class Robot {
  constructor() {
    this.root = new THREE.Group();
    this.paint = mat(PAINT);
    this.dark = mat(DARK);
    this.steel = mat(STEEL, { metalness: 0.4, roughness: 0.4 });
    const J = this.J = Array.from({ length: 7 }, () => new THREE.Group());
    this.root.add(J[0]);
    for (let i = 0; i < 6; i++) J[i].add(J[i + 1]);
    J[2].position.set(0, D.a1, D.d1);
    J[3].position.set(0, 0, D.a2);
    J[4].position.set(0, -D.a3, 0);
    J[5].position.set(0, 0, D.d4);
    J[6].position.set(0, 0, D.d6);
    const { paint, dark, steel } = this;
    // base and turret
    J[0].add(cyl(190, 165, [0, 0, 0], [0, 0, 190], paint), cyl(165, 150, [0, 0, 190], [0, 0, 235], dark));
    const plate = new THREE.Mesh(new THREE.BoxGeometry(330, 294, 110), paint);
    plate.position.set(0, -150, 75);
    J[0].add(plate);
    J[1].add(cyl(155, 135, [0, 0, 235], [0, 0, 330], paint), cyl(120, 120, [-110, D.a1, D.d1], [110, D.a1, D.d1], paint),
      cyl(125, 118, [0, 70, 300], [0, D.a1, D.d1], paint));
    // upper arm
    J[2].add(cyl(86, 74, [0, 0, 0], [0, 0, D.a2], paint), cyl(96, 96, [-98, 0, D.a2], [98, 0, D.a2], dark));
    // elbow housing and forearm root
    J[3].add(cyl(92, 92, [-86, 0, 0], [86, 0, 0], paint), cyl(95, 100, [0, 0, 0], [0, -D.a3, 0], paint),
      cyl(105, 105, [0, -D.a3, -140], [0, -D.a3, 120], paint));
    const feeder = new THREE.Mesh(new THREE.BoxGeometry(120, 150, 210), dark);
    feeder.position.set(0, -D.a3 - 165, -60);
    J[3].add(feeder);
    // forearm, wrist, flange
    J[4].add(cyl(92, 58, [0, 0, 120], [0, 0, D.d4 - 60], paint));
    for (const x of [-58, 58]) J[4].add(cyl(34, 46, [x, 0, D.d4 - 260], [x, 0, D.d4 + 10], paint));
    J[5].add(cyl(52, 52, [-62, 0, 0], [62, 0, 0], dark), cyl(50, 40, [0, 0, 0], [0, 0, 92], paint));
    J[6].add(cyl(33, 33, [0, 0, -24], [0, 0, 0], steel));
    this.tool = new THREE.Group();
    J[6].add(this.tool);
    this.glow = ball(7, [0, 0, 0], new THREE.MeshBasicMaterial({ color: 0xfff2c4 }));
    this.halo = ball(22, [0, 0, 0], new THREE.MeshBasicMaterial({ color: 0xffa52e, transparent: true, opacity: 0.35, depthWrite: false }));
    this.light = new THREE.PointLight(0xffd79a, 0, 900, 1.2);
    this.setJoints([0, -20, -110, 0, -50, 0]);
  }

  setBase(z0) { this.root.position.set(0, 0, -z0); }

  // torch from the cell settings; T is the tool pose on the flange (row-major 4x4)
  setTorch(torch, T) {
    this.tool.clear();
    const red = mat(0xb9302b), copper = mat(0xc98a55, { metalness: 0.15, roughness: 0.45 });
    const colors = [this.dark, this.steel, this.steel, red];
    // bodies are given with the neck bending towards +Y; TOOL tells how the torch is turned on the flange
    const turn = Math.hypot(T[0][3], T[1][3]) > 3 ? Math.atan2(T[1][3], T[0][3]) - Math.PI / 2 : 0;
    const c = Math.cos(turn), s = Math.sin(turn), at2 = (q) => [c * q[0] - s * q[1], s * q[0] + c * q[1], q[2]];
    torch.body.forEach((b, i) => {
      if (b.on === false) return;
      const m = b.name.toLowerCase().includes('sensor') ? mat(0x8a3a35, { transparent: true, opacity: 0.55 }) : colors[Math.min(i, 2)];
      this.tool.add(cyl(b.r, b.r, at2(b.a), at2(b.b), m), ball(b.r, at2(b.b), m));
    });
    if (torch.sensor && torch.sensor.on) {
      const m = mat(0x8a3a35, { transparent: true, opacity: 0.5 });
      for (const b of torch.sensor.parts) {
        const A = new THREE.Vector3(...at2(b.a)), B = new THREE.Vector3(...at2(b.b)), u = B.clone().sub(A).normalize();
        const p0 = A.addScaledVector(u, b.r).toArray(), p1 = B.addScaledVector(u, -b.r).toArray();
        this.tool.add(cyl(b.r, b.r, p0, p1, m), ball(b.r, p0, m), ball(b.r, p1, m));
      }
    }
    const p = new THREE.Vector3(T[0][3], T[1][3], T[2][3]);
    const z = new THREE.Vector3(T[0][2], T[1][2], T[2][2]);
    const at = (d) => p.clone().addScaledVector(z, -d).toArray();
    const so = torch.stickout, nl = torch.nozzle_len, r = torch.nozzle_r;
    this.tool.add(cyl(r, r * 0.86, at(nl), at(so), copper), cyl(1.6, 1.6, at(so), at(0), copper, 10));
    for (const o of [this.glow, this.halo, this.light]) { o.position.copy(p); this.tool.add(o); }
    this.setArc(false);
  }

  setArc(on) {
    this.glow.visible = this.halo.visible = on;
    this.light.intensity = on ? 2.4 : 0;
  }

  setJoints(q) {
    const J = this.J;
    J[1].rotation.z = rad(-q[0]);
    J[2].rotation.x = rad(-q[1]);
    J[3].rotation.x = rad(q[2]);
    J[4].rotation.z = rad(q[3]);
    J[5].rotation.x = rad(q[4]);
    J[6].rotation.z = rad(q[5]);
  }

  setFaded(f) {
    for (const m of [this.paint, this.dark, this.steel]) {
      m.transparent = f;
      m.opacity = f ? 0.28 : 1;
      m.depthWrite = !f;
      m.needsUpdate = true;
    }
  }
}
