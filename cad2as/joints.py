"""Find weld joints in a drawing.

At a point on an edge we look at the cross-section at right angles to the edge.
Every face that touches the point is a ray in that section with metal on one side, so
each body covers an angular interval.  What is left over is air.  An air sector that is
bounded by two different bodies is a place where a weld can go: its opening angle tells
the joint type and its middle is the neutral torch direction.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from .cad import Edge, Model
from .geom import any_perp, rot_axis, unit

SLIVER = 10.0        # air gaps narrower than this (deg) are fit-up, not joints
STEP_DEG = 20.0      # most the opening angle may change from one sample to the next
PARALLEL = np.cos(np.radians(8.0))


@dataclass
class Sector:
    a0: float                 # start angle in the section, degrees
    width: float
    side0: tuple              # (solid, face) bounding the sector at a0
    side1: tuple              # (solid, face) bounding it at a0 + width

    @property
    def mid(self) -> float:
        return self.a0 + self.width / 2


@dataclass
class Section:
    P: np.ndarray
    t: np.ndarray
    e1: np.ndarray
    e2: np.ndarray
    sectors: list
    touching: set             # other solids at this point
    ok: bool = True

    def dir(self, deg: float) -> np.ndarray:
        a = np.radians(deg)
        return np.cos(a) * self.e1 + np.sin(a) * self.e2


def _into_face(face, P, n, t):
    """Unit vector lying in the face, square to the edge, pointing into the face."""
    d = np.cross(n, t)
    ln = np.linalg.norm(d)
    if ln < 1e-6:
        return None
    d = d / ln
    for eps in (0.2, 0.05, 0.01):
        hits = []
        for s in (1.0, -1.0):
            dist, u, v, Q = face.project(P + s * eps * d)
            if dist < 0.5 * eps + 1e-3 and face.contains_uv(u, v, 1e-3) != "out":
                hits.append(s)
        if len(hits) == 1:
            return d * hits[0]
    return None


def _wedge(model: Model, edge: Edge, P, t, e1, e2):
    """Angular interval of metal of the edge's own body: (start, width, label0, label1) or None."""
    if len(edge.faces) != 2:
        return None
    rays = []
    for fid in edge.faces:
        f = model.faces[fid]
        _, u, v, _ = f.project(P)
        try:
            n = f.normal(u, v)
        except Exception:
            return None
        d = _into_face(f, P, n, t)
        if d is None:
            return None
        ang = np.degrees(np.arctan2(d @ e2, d @ e1))
        m = -n
        ccw = (d @ e1) * (m @ e2) - (d @ e2) * (m @ e1) > 0  # metal lies counter-clockwise of this ray
        rays.append((ang, ccw, (edge.solid, fid)))
    (a, ca, la), (b, cb, lb) = rays
    if ca == cb:
        return None
    if not ca:
        a, la, b, lb = b, lb, a, la
    w = (b - a) % 360.0
    if w < 1e-6:
        w = 360.0
    return a % 360.0, w, la, lb


def _half(face, n, t, e1, e2):
    """Interval of metal behind the inside of a face."""
    n = n - (n @ t) * t
    ang = np.degrees(np.arctan2(-n @ e2, -n @ e1))
    lab = (face.solid, face.id)
    return (ang - 90.0) % 360.0, 180.0, lab, lab


def air_sectors(intervals) -> list[Sector]:
    """Complement of a set of (start, width, label0, label1) intervals on the circle."""
    if any(w >= 360.0 - 1e-6 for _, w, _, _ in intervals):
        return []
    # close fit-up slivers by stretching intervals by half a sliver when they nearly touch
    marks = sorted({round(a % 360.0, 4) for a, w, _, _ in intervals}
                   | {round((a + w) % 360.0, 4) for a, w, _, _ in intervals})
    if not marks:
        return []

    def metal(x):
        return any(((x - a) % 360.0) <= w for a, w, _, _ in intervals)

    spans = []
    for k, m in enumerate(marks):
        nxt = marks[(k + 1) % len(marks)]
        w = (nxt - m) % 360.0 or 360.0
        spans.append([m, w, metal(m + w / 2) or w < SLIVER])
    merged = []
    for m, w, is_metal in spans:
        if merged and merged[-1][2] == is_metal:
            merged[-1][1] += w
        else:
            merged.append([m, w, is_metal])
    if len(merged) > 1 and merged[0][2] == merged[-1][2]:
        merged[0][0], merged[0][1] = merged[-1][0], merged[0][1] + merged[-1][1]
        merged.pop()
    out = []
    for m, w, is_metal in merged:
        if is_metal:
            continue
        near = lambda x, y: abs((x - y + 180.0) % 360.0 - 180.0)
        s0 = min(intervals, key=lambda iv: (near(iv[0] + iv[1], m), iv[1]))
        s1 = min(intervals, key=lambda iv: (near(iv[0], m + w), iv[1]))
        out.append(Sector(m % 360.0, w, s0[3], s1[2]))
    return out


def section_at(model: Model, edge: Edge, s: float, tol: float, solids=None) -> Section:
    """Cross-section analysis at arc length s on an edge."""
    P, t = edge.at(s)
    e1 = any_perp(t)
    e2 = np.cross(t, e1)
    sec = Section(P, t, e1, e2, [], set())
    own = _wedge(model, edge, P, t, e1, e2)
    if own is None:
        sec.ok = False
        return sec
    ivs = [own]
    near_e = {}
    for e, dist, sl in model.near_edges(P, tol, skip_solid=edge.solid, solids=solids):
        near_e.setdefault(e.solid, []).append((e, dist, sl))
    near_f = {}
    for f, dist, u, v, w in model.near_faces(P, tol, skip_solid=edge.solid, solids=solids):
        near_f.setdefault(f.solid, []).append((f, dist, u, v, w))
    for b in set(near_e) | set(near_f):
        es = near_e.get(b, [])
        if es:
            para = [(e, d, sl) for e, d, sl in es if abs(e.at(sl)[1] @ t) > PARALLEL]
            if not para or len(para) < len(es):
                sec.ok = False  # next to a corner of the other body: no clean section here
                return sec
            e, _, sl = min(para, key=lambda x: x[1])
            Q, tq = e.at(sl)
            w = _wedge(model, e, Q, tq if tq @ t > 0 else -tq, e1, e2)
            if w is None:
                sec.ok = False
                return sec
            ivs.append(w)
            sec.touching.add(b)
            continue
        f, _, u, v, _ = min(near_f[b], key=lambda x: x[1])
        n = f.normal(u, v)
        if abs(n @ t) > 0.3:
            sec.ok = False
            return sec
        ivs.append(_half(f, n, t, e1, e2))
        sec.touching.add(b)
    sec.sectors = air_sectors(ivs)
    return sec


def kind_of(angle: float) -> str:
    if angle < 60:
        return "Acute fillet"
    if angle <= 120:
        return "Fillet"
    if angle < 150:
        return "Open fillet"
    if angle <= 210:
        return "Butt"
    return "Outside corner"


@dataclass
class Joint:
    id: int
    refs: list                # [{"edge": id, "s0": mm, "s1": mm, "rev": bool}]
    kind: str
    angle: float
    solids: tuple
    length: float
    poly: np.ndarray
    bis: np.ndarray           # outward direction at the middle
    closed: bool = False
    reachable: bool = True    # a straight line of sight out of the joint exists
    one_body: bool = False
    ends: tuple = (0.0, 0.0)  # opening angle at the start and end of poly


def _joint_sectors(sec: Section, own: int, concave: bool):
    """Sectors of a section that count as weld joints."""
    out = []
    for q in sec.sectors:
        a, b = q.side0[0], q.side1[0]
        if a != b:
            if SLIVER < q.width < 330:
                out.append(q)
        elif concave and a == own and 20 < q.width < 165:
            out.append(q)
    return out


def _tri_hit(tris, O, D, tmax):
    """Does the ray O + t D (0 < t < tmax) hit any triangle?"""
    if not len(tris):
        return False
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    h = np.cross(D, e2)
    a = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(a) > 1e-12
    f = np.where(ok, 1.0 / np.where(ok, a, 1), 0)
    s = O - tris[:, 0]
    u = f * np.einsum("ij,ij->i", s, h)
    q = np.cross(s, e1)
    v = f * (q @ D)
    t = f * np.einsum("ij,ij->i", e2, q)
    return bool(np.any(ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-6) & (t < tmax)))


class Scene:
    """Line-of-sight queries: bounding spheres first, exact triangles only where needed."""

    def __init__(self, tris):
        self.tris = tris
        self.c = tris.mean(1) if len(tris) else np.zeros((0, 3))
        self.r = np.linalg.norm(tris - self.c[:, None], axis=2).max(1) if len(tris) else np.zeros(0)
        self.long, self.short = np.nonzero(self.r > 60.0)[0], np.nonzero(self.r <= 60.0)[0]
        self.tree = cKDTree(self.c[self.short]) if len(self.short) else None

    def near(self, P, reach):
        k = self.long
        if self.tree is not None:
            k = np.concatenate([k, self.short[self.tree.query_ball_point(P, reach + 60.0)]]).astype(int)
        return k, self.c[k] - P, self.r[k]

    def blocked(self, P, D, tmax, local) -> bool:
        k, w, r = local
        along = w @ D
        m = (along > -r) & (along < tmax + r)
        m &= np.einsum("ij,ij->i", w, w) - along * along <= r * r + 1e-9
        return bool(m.any()) and _tri_hit(self.tris[k[m]], P, D, tmax)


def line_of_sight(scene: Scene, P, t, bis, width, tmax=250.0) -> bool:
    local = scene.near(P, tmax)
    lim = max(0.0, min(30.0, width / 2 - 12.0))
    for tilt in (0.0, 0.5 * lim, -0.5 * lim, lim, -lim):
        d = rot_axis(t, tilt) @ bis
        for lean in (0.0, 15.0, -15.0):
            dd = rot_axis(np.cross(t, d), lean) @ d
            k, w, r = local
            if not scene.blocked(P + 1.5 * dd, dd, tmax, (k, w - 1.5 * dd, r)):
                return True
    return False


def find(model: Model, tol: float = 0.5, min_len: float = 8.0, solids=None, concave: bool = True,
         progress=None) -> list[Joint]:
    """All joints in the model, longest first."""
    active = [s for s in model.solids if not s.surface and (solids is None or s.id in solids)]
    ids = {s.id for s in active}
    scene = Scene(model.triangles(None))
    raw = []
    # corner radii are short; they only count once they are joined to the straight pieces
    least = lambda e: min_len if e.kind == "line" else min(min_len, 1.5)
    todo = [e for s in active for eid in s.edges for e in (model.edges[eid],)
            if not e.hidden and e.length >= least(e) and len(e.faces) == 2]
    for k, e in enumerate(todo):
        if progress:
            progress(k / max(1, len(todo)))
        raw.extend(_scan_edge(model, e, tol, least(e), ids, concave))
    joints = _dedupe(raw, model, tol)
    joints = [j for j in _chain(joints, model) if j.length >= min_len]
    for j in joints:
        j.reachable = _sight(model, j, scene)
    joints.sort(key=lambda j: (not j.reachable, j.one_body, -j.length))
    for i, j in enumerate(joints):
        j.id = i
    return joints


def _scan_edge(model, e: Edge, tol, min_len, ids, concave):
    L = e.length
    # cheap screening first
    n = int(np.clip(np.ceil(L / 60.0), 3, 14))
    touch = False
    others = ids - {e.solid}
    for k in range(n):
        P, _ = e.at(L * (k + 0.5) / n)
        if model.near_faces(P, tol, skip_solid=e.solid, solids=others):
            touch = True
            break
    if not touch:
        if not concave:
            return []
        P, t = e.at(L / 2)
        e1 = any_perp(t)
        w = _wedge(model, e, P, t, e1, np.cross(t, e1))
        if w is None or not (20 < 360.0 - w[1] < 165):
            return []
    m = int(np.clip(np.ceil(L / (8.0 if e.kind == "line" else 4.0)), 6, 240))
    d = min(0.4, L / 40.0)
    ss = np.concatenate([[d], (np.arange(m) + 0.5) * L / m, [L - d]])
    # other parts crossing the edge (ribs, plates) split it: look at every piece between them
    cuts = np.unique(np.concatenate([[0.0], model.crossings(e, tol, others), [L]]))
    for c0, c1 in zip(cuts, cuts[1:]):
        if c1 - c0 > 0.3:
            h = min(tol + 0.4, 0.25 * (c1 - c0))
            ss = np.concatenate([ss, [c0 + h, (c0 + c1) / 2, c1 - h]])
    ss = np.unique(np.round(np.clip(ss, d, L - d), 4))
    row_at = lambda s: _row(model, e, s, tol, ids, concave)
    rows = [row_at(s) for s in ss]

    # Follow each joint from sample to sample.  Its opening angle may change gradually (saddle
    # welds), but the two bodies on either side stay the same; (a, b) is ordered
    # counter-clockwise so the two sides of a thin joint stay apart.
    runs, active = [], []
    for i, row in enumerate(rows):
        if row is None:                      # unreadable, next to a vertex: bridge one sample
            for r in list(active):
                r["skip"] += 1
                if r["skip"] > 1:
                    active.remove(r)
            continue
        free = list(row)
        for r in list(active):
            near = [x for x in free if x[0] == r["pair"] and abs(x[1] - r["w"][-1]) < STEP_DEG]
            if not near:
                active.remove(r)
                continue
            x = min(near, key=lambda x: abs(x[1] - r["w"][-1]))
            free.remove(x)
            r["idx"].append(i)
            r["w"].append(x[1])
            r["skip"] = 0
        for pair, w in free:
            r = {"pair": pair, "idx": [i], "w": [w], "skip": 0}
            active.append(r)
            runs.append(r)

    out = []
    for r in runs:
        pair, idx, ws = r["pair"], r["idx"], r["w"]
        i, j = idx[0], idx[-1]
        has = lambda row, w: row is not None and any(p == pair and abs(x - w) < STEP_DEG for p, x in row)
        s0 = _run_end(model, e, lambda s: has(row_at(s), ws[0]), row_at, ss[i], ss[i - 1] if i else 0.0, i == 0, tol, ids)
        s1 = _run_end(model, e, lambda s: has(row_at(s), ws[-1]), row_at, ss[j], ss[j + 1] if j < len(ss) - 1 else L,
                      j == len(ss) - 1, tol, ids)
        if s1 - s0 < min_len:
            continue
        # outward direction in the middle, or at the nearest sample that shows the joint
        order = sorted(idx, key=lambda k: abs(ss[k] - (s0 + s1) / 2))
        q = None
        for at, w in [((s0 + s1) / 2, ws[idx.index(order[0])])] + [(float(ss[k]), ws[idx.index(k)]) for k in order[:3]]:
            sec = section_at(model, e, at, tol, ids)
            q = next((q for q in _joint_sectors(sec, e.solid, concave)
                      if (q.side0[0], q.side1[0]) == pair and abs(q.width - w) < STEP_DEG), None) if sec.ok else None
            if q is not None:
                break
        if q is None:
            continue
        d_out, angle = sec.dir(q.mid), float(np.median(ws))
        out.append(Joint(-1, [{"edge": e.id, "s0": float(s0), "s1": float(s1), "rev": False,
                               "out": [round(float(x), 6) for x in d_out]}],
                         kind_of(angle), angle, tuple(sorted(set(pair))), float(s1 - s0), _poly(e, s0, s1), d_out,
                         closed=bool(e.closed and s1 - s0 > L - 0.2), one_body=pair[0] == pair[1],
                         ends=(float(ws[0]), float(ws[-1]))))
    return out


def _row(model, e, s, tol, ids, concave):
    """Joints at one point of an edge: [((solid, solid), opening angle)], or None when unreadable."""
    sec = section_at(model, e, float(s), tol, ids)
    if not sec.ok:
        return None
    return [((q.side0[0], q.side1[0]), float(q.width)) for q in _joint_sectors(sec, e.solid, concave)]


def _bisect(good, sg, sb):
    for _ in range(14):
        if abs(sg - sb) < 0.02:
            break
        m = (sg + sb) / 2
        if good(m):
            sg = m
        else:
            sb = m
    return float(sg)


def _run_end(model, e: Edge, good, row_at, sg, sb, at_edge_end, tol, ids):
    """Exact end of a joint between a good sample sg and the next bad sample (or the edge end) sb."""
    if at_edge_end:
        return float(sb)
    s = _bisect(good, sg, sb)
    step = 0.05 if sb > sg else -0.05
    probe = float(np.clip(s + step, 0.0, e.length))
    if row_at(probe) is not None:
        return s  # the joint really changes here
    # unreadable: some edge of another body crosses.  The joint ends where it crosses.
    P, t = e.at(s)
    reach = 3 * tol + 1.0
    best = None
    for f, _, sl in model.near_edges(P, reach, skip_solid=e.solid, solids=ids):
        if abs(f.at(sl)[1] @ t) > PARALLEL:
            continue
        x = s
        for _ in range(12):
            x = model.arc_length_of(e, f.at(sl)[0])
            sl = model.arc_length_of(f, e.at(x)[0])
        if np.linalg.norm(e.at(x)[0] - f.at(sl)[0]) > 1.5 * tol + 0.05:
            continue
        ahead = (x - s) * np.sign(step)
        if -0.02 <= ahead <= reach and (best is None or ahead < best[0]):
            best = (ahead, x)
    if best is not None:
        return float(np.clip(best[1], 0.0, e.length))
    return float(np.clip(sb, 0, e.length)) if abs(sb - s) <= tol + 0.1 and sb in (0.0, e.length) else s


def _poly(e: Edge, s0, s1):
    if e.kind == "line":
        return np.array([e.at(s0)[0], e.at(s1)[0]])
    n = int(np.clip((s1 - s0) / max(e.length, 1e-9) * 72, 6, 72)) + 1
    return np.array([e.at(s)[0] for s in np.linspace(s0, s1, n)])


def _dist_to_poly(P, poly):
    a, d = poly[:-1], np.diff(poly, axis=0)
    l2 = np.einsum("ij,ij->i", d, d)
    t = np.clip(np.einsum("ij,ij->i", P - a, d) / np.where(l2 > 0, l2, 1), 0, 1)
    return float(np.linalg.norm(a + d * t[:, None] - P, axis=1).min())


def _dedupe(raw, model, tol):
    """The same joint is found from the edges of both bodies: keep one."""
    out = []
    lim = max(1.0, 2 * tol)
    for j in sorted(raw, key=lambda x: -x.length):
        dup = False
        for k in out:
            if k.solids != j.solids or abs(k.angle - j.angle) > 20 or k.bis @ j.bis < 0.8:
                continue
            probe = [j.poly[0], j.poly[len(j.poly) // 2], j.poly[-1], (j.poly[0] + j.poly[-1]) / 2]
            if len(j.poly) > 2:
                probe = probe[:3]
            if all(_dist_to_poly(p, k.poly) < lim for p in probe):
                dup = True
                break
        if not dup:
            out.append(j)
    return out


def _chain(joints, model, gap=0.3, bend=12.0):
    """Join tangent-continuous pieces (straight, corner radius, straight ...) into one seam."""
    cosb = np.cos(np.radians(bend))
    ends = lambda j: (j.poly[0], unit(j.poly[1] - j.poly[0]), j.poly[-1], unit(j.poly[-1] - j.poly[-2]))
    pool = [j for j in joints if not j.closed]
    done = [j for j in joints if j.closed]
    while pool:
        cur = pool.pop(0)
        grew = True
        while grew and not cur.closed:
            grew = False
            a0, ta, b0, tb = ends(cur)
            for k, other in enumerate(pool):
                if other.solids != cur.solids or other.one_body != cur.one_body:
                    continue
                p0, tp, p1, tq = ends(other)
                like = lambda x, y: abs(x - y) < STEP_DEG      # same opening angle where they meet
                (wa, wb), (v0, v1) = cur.ends, other.ends
                flip = lambda j: ([dict(r, rev=not r["rev"]) for r in reversed(j.refs)], j.poly[::-1])
                if np.linalg.norm(b0 - p0) < gap and tb @ tp > cosb and like(wb, v0):
                    refs, poly, w = cur.refs + other.refs, np.vstack([cur.poly, other.poly[1:]]), (wa, v1)
                elif np.linalg.norm(b0 - p1) < gap and tb @ -tq > cosb and like(wb, v1):
                    r2, p2 = flip(other)
                    refs, poly, w = cur.refs + r2, np.vstack([cur.poly, p2[1:]]), (wa, v0)
                elif np.linalg.norm(a0 - p1) < gap and tq @ ta > cosb and like(wa, v1):
                    refs, poly, w = other.refs + cur.refs, np.vstack([other.poly, cur.poly[1:]]), (v0, wb)
                elif np.linalg.norm(a0 - p0) < gap and -tp @ ta > cosb and like(wa, v0):
                    r2, p2 = flip(other)
                    refs, poly, w = r2 + cur.refs, np.vstack([p2, cur.poly[1:]]), (v1, wb)
                else:
                    continue
                angle = (cur.angle * cur.length + other.angle * other.length) / (cur.length + other.length)
                cur = Joint(-1, refs, kind_of(angle), angle, cur.solids, cur.length + other.length, poly, cur.bis,
                            one_body=cur.one_body, ends=w)
                cur.closed = bool(len(refs) > 1 and np.linalg.norm(poly[0] - poly[-1]) < gap)
                cur.bis = np.array(max(refs, key=lambda r: r["s1"] - r["s0"])["out"])
                pool.pop(k)
                grew = True
                break
        done.append(cur)
    return done


def _sight(model, j: Joint, scene: Scene) -> bool:
    refs = sorted(j.refs, key=lambda r: r["s0"] - r["s1"])[:4]      # longest pieces
    for r in refs:
        e = model.edges[r["edge"]]
        for f in (0.5, 0.25, 0.75):
            s = r["s0"] + f * (r["s1"] - r["s0"])
            P, t = e.at(s)
            out = np.array(r["out"])
            if e.kind != "line":            # the outward direction turns with the edge
                sec = section_at(model, e, s, 0.5)
                qs = [q for q in sec.sectors if {q.side0[0], q.side1[0]} == set(j.solids)] if sec.ok else []
                if not qs:
                    continue
                out = max((sec.dir(q.mid) for q in qs), key=lambda d: d @ out if f == 0.5 else 1)
            d = out - (out @ t) * t
            if np.linalg.norm(d) > 1e-6 and line_of_sight(scene, P, t, unit(d), j.angle):
                return True
    return False
