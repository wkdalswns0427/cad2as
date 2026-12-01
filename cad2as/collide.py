"""Clearance between the torch/arm and the work, and between the torch and the arm itself.

The torch is a set of spheres; the work is the display mesh, subdivided so that a
KD-tree on triangle centres finds every triangle that can matter.  The robot's own links
are cylinders with round ends.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from .geom import T_inv, rotz


def against(who: str):
    """What touches what: ('Nozzle', 'the work') or ('Torch body', "the robot's forearm")."""
    a, _, b = str(who).partition(" > ")
    return a, f"the robot's {b}" if b else "the work"


def torch_turn(cell) -> float:
    """How far the torch is turned on the flange (deg), seen from the side its neck bends to."""
    p = cell.T_tool[:2, 3]
    return float(np.degrees(np.arctan2(p[1], p[0]))) - 90.0 if np.hypot(*p) > 3 else 0.0


def subdivide(tris: np.ndarray, max_edge: float, limit: int = 400_000) -> np.ndarray:
    """Split triangles until no edge is longer than max_edge."""
    done = []
    todo = np.asarray(tris, float).reshape(-1, 3, 3)
    while len(todo):
        e = np.stack([todo[:, 1] - todo[:, 0], todo[:, 2] - todo[:, 1], todo[:, 0] - todo[:, 2]], 1)
        L = np.linalg.norm(e, axis=2)
        k = L.argmax(1)
        big = L.max(1) > max_edge
        done.append(todo[~big])
        if sum(len(d) for d in done) + 2 * big.sum() > limit:
            done.append(todo[big])
            break
        t, kk = todo[big], k[big]
        i = np.arange(len(t))
        a, b, c = t[i, kk], t[i, (kk + 1) % 3], t[i, (kk + 2) % 3]
        m = (a + b) / 2
        todo = np.concatenate([np.stack([a, m, c], 1), np.stack([m, b, c], 1)]) if len(t) else np.zeros((0, 3, 3))
    return np.concatenate(done) if done else np.zeros((0, 3, 3))


def point_tri_dist(P, T):
    """Distances of points P (N, 3) to triangles T (N, 3, 3), pairwise (Ericson)."""
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    ab, ac, ap = b - a, c - a, P - a
    dot = lambda x, y: np.einsum("ij,ij->i", x, y)
    d1, d2 = dot(ab, ap), dot(ac, ap)
    bp = P - b
    d3, d4 = dot(ab, bp), dot(ac, bp)
    cp = P - c
    d5, d6 = dot(ab, cp), dot(ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    safe = lambda n, d: n / np.where(np.abs(d) > 1e-30, d, 1.0)
    denom = va + vb + vc
    v, w = safe(vb, denom), safe(vc, denom)
    Q = a + ab * v[:, None] + ac * w[:, None]
    t = np.clip(safe(d4 - d3, (d4 - d3) + (d5 - d6)), 0, 1)
    m = (va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0)
    Q = np.where(m[:, None], b + (c - b) * t[:, None], Q)
    t = np.clip(safe(d2, d2 - d6), 0, 1)
    m = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
    Q = np.where(m[:, None], a + ac * t[:, None], Q)
    t = np.clip(safe(d1, d1 - d3), 0, 1)
    m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
    Q = np.where(m[:, None], a + ab * t[:, None], Q)
    m = (d6 >= 0) & (d5 <= d6)
    Q = np.where(m[:, None], c, Q)
    m = (d3 >= 0) & (d4 <= d3)
    Q = np.where(m[:, None], b, Q)
    m = (d1 <= 0) & (d2 <= 0)
    Q = np.where(m[:, None], a, Q)
    return np.linalg.norm(P - Q, axis=1)


class Work:
    """The part (and fixture) as an obstacle."""

    def __init__(self, tris, max_edge: float = 40.0):
        self.tris = subdivide(tris, max_edge)
        if len(self.tris):
            self.cen = self.tris.mean(1)
            self.rad = float(np.linalg.norm(self.tris - self.cen[:, None], axis=2).max())
            self.tree = cKDTree(self.cen)
        else:
            self.tree = None

    def distance(self, P, reach) -> np.ndarray:
        """Distance of each point to the work; inf when further than reach (scalar or per point)."""
        P = np.asarray(P, float).reshape(-1, 3)
        out = np.full(len(P), np.inf)
        if self.tree is None or not len(P):
            return out
        reach = np.broadcast_to(np.asarray(reach, float), (len(P),))
        near, _ = self.tree.query(P, distance_upper_bound=float(reach.max()) + self.rad)
        idx = np.nonzero(near <= reach + self.rad)[0]
        for s in range(0, len(idx), 4000):
            part = idx[s:s + 4000]
            lists = self.tree.query_ball_point(P[part], reach[part] + self.rad)
            n = np.array([len(x) for x in lists])
            if not n.sum():
                continue
            tri = np.concatenate([np.asarray(x, int) for x in lists if x])
            own = np.repeat(np.arange(len(part)), n)
            d = point_tri_dist(P[part][own], self.tris[tri])
            best = np.full(len(part), np.inf)
            np.minimum.at(best, own, d)
            out[part] = best
        return out


class Torch:
    """Spheres fixed to the flange and, optionally, to the forearm and wrist."""

    def __init__(self, cell):
        t = cell["torch"]
        self.clear = float(t["clearance"])
        fl = cell["robot"].get("floor_z")
        self.floor = None if fl in (None, "") else float(fl)     # base Z of the floor or table
        C, R, N = [], [], []
        Tt = cell.T_tool
        p, z, x = Tt[:3, 3], Tt[:3, 2], Tt[:3, 0]
        y = np.cross(z, x)
        so, nr, nl = float(t["stickout"]), float(t["nozzle_r"]), float(t["nozzle_len"])
        rim = 2.0
        for k in range(16):  # flat nozzle end: a ring of small spheres
            a = 2 * np.pi * k / 16
            C.append(p - z * (so + rim) + (nr - rim) * (np.cos(a) * x + np.sin(a) * y))
            R.append(rim)
            N.append("Nozzle")
        for d in np.arange(so + nr, so + nl, nr * 0.6):
            C.append(p - z * d)
            R.append(nr)
            N.append("Nozzle")
        sensor = t.get("sensor") or {}
        turn = rotz(torch_turn(cell))       # bodies are given with the neck bending towards +Y
        for b in list(t["body"]) + (list(sensor.get("parts", [])) if sensor.get("on") else []):
            if not b.get("on", True):
                continue
            a, e, r = turn @ np.array(b["a"], float), turn @ np.array(b["b"], float), float(b["r"])
            L = np.linalg.norm(e - a)
            lo, hi = min(r, L / 2), max(L - r, L / 2)
            n = max(1, int(np.ceil((hi - lo) / (0.6 * r))))
            u = (e - a) / L if L > 0 else np.zeros(3)
            for s in np.linspace(lo, hi, n + 1) if hi > lo else [lo]:
                C.append(a + u * s)
                R.append(r)
                N.append(b["name"])
        self.C, self.R, self.N = np.array(C), np.array(R), np.array(N)
        self.arm = []
        if t.get("arm", True):
            self.arm = [(5, np.array([[0, 0, 0]]), 88.0, "Wrist")]
            zs = np.arange(330.0, 1000.0, 60.0)
            self.arm.append((4, np.column_stack([0 * zs, 0 * zs, zs]), 78.0, "Forearm"))
            zs = np.arange(-60.0, 331.0, 78.0)
            self.arm.append((4, np.column_stack([0 * zs, 0 * zs, zs]), 115.0, "Forearm"))
        # the robot's own links: link frame, ends, radius (BA006L drawing, 90202-1144DEB 3.2)
        self.own = [(4, (0, 0, 330), (0, 0, 1000), 78.0, "forearm"), (4, (0, 0, -60), (0, 0, 330), 115.0, "forearm"),
                    (5, (0, 0, -1), (0, 0, 1), 88.0, "wrist"), (2, (0, 0, 0), (0, 0, 820), 110.0, "upper arm"),
                    (1, (0, 0, 300), (0, 165, 430), 190.0, "shoulder"), (0, (0, 0, 0), (0, 0, 300), 190.0, "base")] \
            if t.get("own", True) else []
        self.mid = (self.C.min(0) + self.C.max(0)) / 2
        self.size = float((np.linalg.norm(self.C - self.mid, axis=1) + self.R).max())

    def own_gap(self, Tf, links):
        """Gap between the torch and the robot's own links; inf where it is not small."""
        n = len(Tf)
        gap, who = np.full(n, np.inf), np.full(n, "", dtype=object)
        reach = self.clear + 3.0

        def line(P, a, b):
            u = np.subtract(b, a, dtype=float)
            s = np.clip((P - a) @ u / (u @ u), 0, 1)
            return np.linalg.norm(P - a - s[..., None] * u, axis=-1)

        M = np.einsum("nij,j->ni", Tf[:, :3, :3], self.mid) + Tf[:, :3, 3]
        for j, a, b, r, name in self.own:
            T = links[j]
            near = line(np.einsum("nji,nj->ni", T[:, :3, :3], M - T[:, :3, 3]), a, b) - r - self.size < reach
            k = np.nonzero(near)[0]
            if not len(k):
                continue
            rel = np.einsum("nji,njk->nik", T[k, :3, :3], Tf[k, :3, :3])
            off = np.einsum("nji,nj->ni", T[k, :3, :3], Tf[k, :3, 3] - T[k, :3, 3])
            d = line(np.einsum("nij,kj->nki", rel, self.C) + off[:, None], a, b) - r - self.R
            i = d.argmin(1)
            g = d[np.arange(len(k)), i]
            m = (g < reach) & (g < gap[k])
            gap[k[m]] = g[m]
            who[k[m]] = [f"{self.N[x]} > {name}" for x in i[m]]
        return gap, who

    def check(self, work: Work, T_base_part, Tf, links=None):
        """Clearance of each flange pose Tf (N, 4, 4).

        Returns (gap, name): smallest gap to the work (negative = overlap) and the part of
        the torch or arm it belongs to.  inf means nothing is near.
        """
        Tf = np.asarray(Tf, float)
        n = len(Tf)
        gap, who = np.full(n, np.inf), np.full(n, "", dtype=object)
        inv = T_inv(T_base_part)

        def run(T, C, R, names):
            R = np.broadcast_to(np.asarray(R, float), (len(C),))
            X = np.einsum("nij,kj->nki", T[:, :3, :3], C) + T[:, None, :3, 3]
            over = X[:, :, 2] - self.floor if self.floor is not None else None
            X = X @ inv[:3, :3].T + inv[:3, 3]
            d = work.distance(X.reshape(-1, 3), np.tile(R + self.clear + 2.0, n)).reshape(n, len(C)) - R
            if over is not None:
                d = np.minimum(d, np.where(over - R < 10.0, over - R, np.inf))
            k = d.argmin(1)
            g = d[np.arange(n), k]
            m = g < gap
            gap[m] = g[m]
            nm = np.broadcast_to(np.asarray(names, dtype=object), (len(C),))
            who[m] = nm[k[m]]

        run(Tf, self.C, self.R, self.N)
        if links is not None:
            for j, C, r, name in self.arm:      # empty when the arm is not to be checked
                run(links[j], C, r, name)
            if self.own:
                g, w = self.own_gap(Tf, links)
                m = g < gap
                gap[m], who[m] = g[m], w[m]
        return gap, who
