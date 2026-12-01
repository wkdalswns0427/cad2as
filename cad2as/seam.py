"""A weld seam: one or more drawing edges run end to end, with a torch frame at every point."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .cad import CadError, Model
from .geom import interp_T, T_make, unit
from .joints import Sector, kind_of, section_at

BEND = 12.0          # corners sharper than this (deg) get a blended re-orientation
ARC_MAX = 90.0       # largest arc per circular move: keeps the torch angle within 2-3 deg between points
CHORD = 0.15         # chord error for free-form curves, mm


@dataclass
class Frame:
    """Torch-relevant geometry at one point of a seam."""
    P: np.ndarray
    t: np.ndarray        # travel direction
    out: np.ndarray      # middle of the air sector, pointing out of the joint
    width: float         # opening angle of the joint
    side0: np.ndarray    # along the metal on either side, pointing away from the root
    side1: np.ndarray


@dataclass
class Key:
    S: float
    f: Frame
    kind: str            # start, line, mid (of an arc), arc (end of an arc)


class Piece:
    def __init__(self, model: Model, ref: dict, tol: float):
        self.model, self.tol = model, tol
        self.edge = model.edges[ref["edge"]]
        L = self.edge.length
        self.s0 = float(np.clip(ref.get("s0", 0.0), 0, L))
        self.s1 = float(np.clip(ref["s1"] if ref.get("s1") is not None else L, 0, L))
        if self.s1 < self.s0:
            self.s0, self.s1 = self.s1, self.s0
        self.rev = bool(ref.get("rev", False))
        self.out = ref.get("out")       # side to weld from, when the joint finder knows it
        self.length = self.s1 - self.s0
        if self.length < 0.5:
            raise CadError("This edge section is shorter than 0.5 mm.")
        self._cache = {}

    def s_of(self, x: float) -> float:
        x = float(np.clip(x, 0, self.length))
        return self.s1 - x if self.rev else self.s0 + x

    def point(self, x: float):
        P, t = self.edge.at(self.s_of(x))
        return P, -t if self.rev else t

    def ends(self):
        return self.point(0)[0], self.point(self.length)[0]


class Seam:
    def __init__(self, model: Model, refs: list, out=None, tol: float = 0.5, reverse: bool = False, solids=None):
        if not refs:
            raise CadError("No edges selected.")
        self.model, self.tol, self.solids = model, tol, solids
        pieces = [Piece(model, r, tol) for r in refs]
        self.pieces = _order(pieces)
        if reverse:
            self.pieces = self.pieces[::-1]
            for p in self.pieces:
                p.rev = not p.rev
        self.starts = np.concatenate([[0.0], np.cumsum([p.length for p in self.pieces])])
        self.length = float(self.starts[-1])
        a, b = self.pieces[0].ends()[0], self.pieces[-1].ends()[1]
        self.closed = bool(np.linalg.norm(a - b) < 0.3 and self.length > 5.0)
        self._keys = {}
        self._want = None       # (solid0, solid1, width) of the chosen air sector, seen along the edge
        self._pick_sector(out)
        self.angle = self.mid_frame.width
        self.kind = kind_of(self.angle) if self.joined else "Edge"

    # ---- choosing the side to weld from ----------------------------------
    def _sector_list(self, piece: Piece, x: float):
        sec = section_at(self.model, piece.edge, piece.s_of(x), self.tol, self.solids)
        return sec if sec.ok else None

    def _usable_section(self, piece: Piece, x: float):
        """Section at x, or at the nearest readable point of the piece (ends touch other bodies)."""
        L = piece.length
        x = float(np.clip(x, 0, L))
        for d in (0.0, 0.3, 0.8, 1.5, 3.0, 6.0, 12.0, 25.0):
            for y in ((x + d, x - d) if x < L / 2 else (x - d, x + d)):
                if 0.0 <= y <= L and (d > 0 or 0.02 < y < L - 0.02 or self.pieces[0].edge.closed):
                    sec = self._sector_list(piece, y)
                    if sec is not None and sec.sectors:
                        return sec
        return None

    def _pick_sector(self, out):
        k = int(np.argmax([p.length for p in self.pieces]))
        piece = self.pieces[k]
        sec = self._usable_section(piece, piece.length / 2)
        if sec is None:
            raise CadError("The surfaces next to this edge could not be read, so there is no torch direction for it.")
        qs = sec.sectors
        out = piece.out if piece.out is not None else out
        if out is not None:
            v = np.asarray(out, float)
            q = max(qs, key=lambda q: sec.dir(q.mid) @ v)
        else:
            joint = [q for q in qs if q.side0[0] != q.side1[0]]
            q = max(joint or qs, key=lambda q: q.width if q.width < 300 else 0)
        self._want = (q.side0[0], q.side1[0], q.width)
        self._ref_dir = sec.dir(q.mid)
        self.joined = q.side0[0] != q.side1[0] or q.width < 165
        self.solid_pair = tuple(sorted({q.side0[0], q.side1[0]}))
        self._k_mid = k
        self.mid_frame = self.frame_in(piece, piece.length / 2)
        self.out_mid = self.mid_frame.out

    def _match(self, sec, prefer=None) -> Sector:
        a, b, w = self._want

        def cost(q):
            same = (q.side0[0], q.side1[0]) == (a, b)
            swap = (q.side0[0], q.side1[0]) == (b, a)
            c = abs(q.width - w) + (0 if same else 25 if swap else 120)
            if prefer is not None:
                c += 40 * (1 - sec.dir(q.mid) @ prefer)
            return c
        return min(sec.sectors, key=cost)

    # ---- frames ------------------------------------------------------------
    def frame_in(self, piece: Piece, x: float) -> Frame:
        key = round(float(x), 3)
        if key in piece._cache:
            return piece._cache[key]
        P, t = piece.point(x)
        sec = self._usable_section(piece, x)
        if sec is None:
            base = piece._cache[min(piece._cache, key=lambda k: abs(k - x))] if piece._cache else self.mid_frame
            out, s0, s1, w = base.out, base.side0, base.side1, base.width
        else:
            prefer = self._ref_dir if piece.edge.kind == "line" and len(self.pieces) == 1 else None
            q = self._match(sec, prefer)
            out, s0, s1, w = sec.dir(q.mid), sec.dir(q.a0), sec.dir(q.a0 + q.width), q.width
        sq = lambda v: unit(v - (v @ t) * t)
        fr = Frame(P, t, sq(out), float(w), sq(s0), sq(s1))
        piece._cache[key] = fr
        return fr

    def locate(self, S: float):
        S = float(np.clip(S, 0, self.length))
        k = int(np.clip(np.searchsorted(self.starts, S, side="right") - 1, 0, len(self.pieces) - 1))
        return k, S - self.starts[k]

    def frame(self, S: float) -> Frame:
        k, x = self.locate(S)
        return self.frame_in(self.pieces[k], x)

    # ---- key points of an interval -------------------------------------------
    def keys(self, Sa: float, Sb: float, arcs: bool = True, blend: float = 6.0) -> list[Key]:
        """Points a robot program needs to run from Sa to Sb."""
        tag = (round(float(Sa), 4), round(float(Sb), 4), arcs, blend)
        if tag not in self._keys:
            self._keys[tag] = self._make_keys(Sa, Sb, arcs, blend)
        return self._keys[tag]

    def _make_keys(self, Sa, Sb, arcs, blend):
        Sa, Sb = float(np.clip(Sa, 0, self.length)), float(np.clip(Sb, 0, self.length))
        if Sb - Sa < 0.5:
            raise CadError("The weld is shorter than 0.5 mm after trimming.")
        out: list[Key] = []
        for k, p in enumerate(self.pieces):
            a, b = max(Sa, self.starts[k]), min(Sb, self.starts[k + 1])
            if b - a < 1e-6:
                continue
            xa, xb = a - self.starts[k], b - self.starts[k]
            ks = self._piece_keys(p, xa, xb, arcs)
            for key in ks:
                key.S += self.starts[k]
            if not out:
                ks[0].kind = "start"
                out = ks
                continue
            prev, cur = out[-1], ks[0]
            turn = np.degrees(np.arccos(np.clip(prev.f.t @ cur.f.t, -1, 1)))
            swing = np.degrees(np.arccos(np.clip(prev.f.out @ cur.f.out, -1, 1)))
            if turn < BEND and swing < BEND:
                out += ks[1:]
                continue
            # a real corner: turn the torch smoothly over +-blend mm
            S = prev.S
            lo = max(Sa, self.starts[max(0, k - 1)], S - blend)
            hi = min(Sb, self.starts[k + 1], S + blend)
            mid = _mean_frame(prev.f, cur.f, prev.f.P)
            head = [q for q in out if q.S <= lo + 1e-6]
            if not head or head[-1].S < lo - 1e-6:
                head.append(Key(lo, self._side_frame(k - 1, lo), "line" if head else "start"))
            tail = [q for q in ks if q.S >= hi - 1e-6]
            tail_first = Key(hi, self._side_frame(k, hi), "line")
            straight = p.edge.kind == "line"
            out = head + [Key(S, mid, "line")] + ([tail_first] if straight else [])
            if straight:
                out += [q for q in tail if q.S > hi + 1e-6]
            else:
                sub = self._piece_keys(p, max(xa, hi - self.starts[k]), xb, arcs)
                for q in sub:
                    q.S += self.starts[k]
                sub[0].kind = "line"
                out += sub
        out[0].kind = "start"
        return out

    def _side_frame(self, k, S):
        return self.frame_in(self.pieces[k], S - self.starts[k])

    def _piece_keys(self, p: Piece, xa, xb, arcs) -> list[Key]:
        e = p.edge
        F = lambda x: self.frame_in(p, x)
        if e.kind == "line":
            return [Key(xa, F(xa), "line"), Key(xb, F(xb), "line")]
        if e.kind == "circle":
            R = e.circle()[2]
            sweep = np.degrees((xb - xa) / R)
            if xb - xa < 8.0 and (xb - xa) ** 2 / (8 * R) < CHORD:
                return [Key(xa, F(xa), "line"), Key(xb, F(xb), "line")]   # too short to be worth a circular move
            if arcs:
                n = max(1, int(np.ceil(sweep / ARC_MAX - 1e-9)))
                out = [Key(xa, F(xa), "line")]
                for i in range(n):
                    x0, x1 = xa + (xb - xa) * i / n, xa + (xb - xa) * (i + 1) / n
                    out += [Key((x0 + x1) / 2, F((x0 + x1) / 2), "mid"), Key(x1, F(x1), "arc")]
                return out
            step = np.degrees(2 * np.arccos(max(0.0, 1 - CHORD / R)))
            n = max(2, int(np.ceil(sweep / max(step, 2.0))))
            return [Key(x, F(x), "line") for x in np.linspace(xa, xb, n + 1)]
        # free-form: split until the chord error and the turn per step are small
        xs = [xa, xb]

        def split(x0, x1, depth):
            P0, t0 = p.point(x0)
            P1, t1 = p.point(x1)
            xm = (x0 + x1) / 2
            Pm, tm = p.point(xm)
            c = P1 - P0
            lc = np.linalg.norm(c)
            dev = np.linalg.norm(np.cross(c, Pm - P0)) / lc if lc > 1e-9 else np.linalg.norm(Pm - P0)
            turn = max(np.degrees(np.arccos(np.clip(t0 @ tm, -1, 1))), np.degrees(np.arccos(np.clip(tm @ t1, -1, 1))))
            if depth < 12 and x1 - x0 > 1.0 and (dev > CHORD or turn > 6.0 or depth < 2):
                split(x0, xm, depth + 1)
                xs.append(xm)
                split(xm, x1, depth + 1)

        split(xa, xb, 0)
        return [Key(x, F(x), "line") for x in sorted(set(xs))]

    def polyline(self, n_per_arc: int = 24) -> np.ndarray:
        pts = []
        for p in self.pieces:
            n = 2 if p.edge.kind == "line" else max(6, int(n_per_arc * min(1.0, p.length / p.edge.length) * 3))
            xs = np.linspace(0, p.length, n)
            pts += [p.point(x)[0] for x in (xs if not pts else xs[1:])]
        return np.array(pts)


def _mean_frame(a: Frame, b: Frame, P) -> Frame:
    def basis(f):
        return np.column_stack([f.t, f.out, np.cross(f.t, f.out)])
    M = interp_T(T_make(basis(a), P), T_make(basis(b), P), 0.5)[:3, :3]
    t, out = M[:, 0], M[:, 1]
    sq = lambda v: unit(v - (v @ t) * t) if np.linalg.norm(v - (v @ t) * t) > 1e-6 else out
    return Frame(P, t, out, (a.width + b.width) / 2, sq(a.side0 + b.side0), sq(a.side1 + b.side1))


def _order(pieces):
    """Put pieces end to end; directions follow the first connection found."""
    if len(pieces) == 1:
        return pieces
    gap = 0.5
    rest = list(pieces)
    chain = [rest.pop(0)]
    # let the first piece run so that its end meets a neighbour when possible
    a, b = chain[0].ends()
    touch = lambda P, q: any(np.linalg.norm(P - x) < gap for x in q.ends())
    if rest and not any(touch(b, q) for q in rest) and any(touch(a, q) for q in rest):
        chain[0].rev = not chain[0].rev
    grew = True
    while rest and grew:
        grew = False
        tail, head = chain[-1].ends()[1], chain[0].ends()[0]
        for q in list(rest):
            qa, qb = q.ends()
            if np.linalg.norm(qa - tail) < gap:
                chain.append(q)
            elif np.linalg.norm(qb - tail) < gap:
                q.rev = not q.rev
                chain.append(q)
            elif np.linalg.norm(qb - head) < gap:
                chain.insert(0, q)
            elif np.linalg.norm(qa - head) < gap:
                q.rev = not q.rev
                chain.insert(0, q)
            else:
                continue
            rest.remove(q)
            grew = True
            break
    if rest:
        raise CadError("The selected edges do not meet end to end. Make them separate welds.")
    return chain
