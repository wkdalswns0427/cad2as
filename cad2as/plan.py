"""Turn a job into robot poses and check them.

For every weld the planner tries many torch rolls and both wrist configurations, keeps the
ones the arm can really run (reach, limits, no flips, no wrist singularity) and takes the
best one whose torch and arm stay clear of the work.  Between welds it goes straight if
that is clear, otherwise it lifts, backs off or goes through home.  Waypoints set by the
operator are followed exactly and only checked.
"""

from __future__ import annotations

import copy
import json
from dataclasses import dataclass, field

import numpy as np

from . import job as jobmod
from .cad import CadError, Model
from .cell import Cell
from .collide import Torch, Work, against
from .geom import (T_inv, T_make, arc_point, circle_through, interp_T, rot_angle, rot_axis, unit)
from .seam import Seam

STEP_MM = 8.0
STEP_DEG = 4.0


@dataclass
class Issue:
    level: str            # error, warn, info
    where: str            # step id, setup id or ""
    text: str
    fix: dict | None = None

    def dict(self):
        return {"level": self.level, "where": self.where, "text": self.text, "fix": self.fix}


@dataclass
class Pass:
    keys: list            # [(kind, T in part coordinates)]
    S: tuple


@dataclass
class WeldPlan:
    op: dict
    seam: Seam
    passes: list
    roll: float = 0.0
    mode: str = "fixed"
    wrist: int = -1
    Q: np.ndarray | None = None       # joints along approach, weld passes and retract
    q_in: np.ndarray | None = None    # joints at the approach point
    q_out: np.ndarray | None = None
    gap: float = np.inf
    who: str = ""
    ok: bool = False
    stats: dict = field(default_factory=dict)


@dataclass
class Via:
    T: np.ndarray         # tool pose in part coordinates
    motion: str           # J or L
    wrist: int | None = None
    auto: bool = True
    name: str = ""
    home: bool = False    # go to the home pose instead


@dataclass
class SetupPlan:
    setup: dict
    F: np.ndarray                     # work frame in part coordinates
    T_bp: np.ndarray                  # part in base coordinates
    items: list = field(default_factory=list)   # ("via", Via) ("weld", WeldPlan) ("pause", op) ("as", op)


@dataclass
class Plan:
    job: dict
    cell: Cell
    setups: list
    issues: list

    @property
    def errors(self):
        return [i for i in self.issues if i.level == "error"]


# ---- path sampling ---------------------------------------------------------

def sample_line(Ta, Tb, mm=STEP_MM, deg=STEP_DEG):
    d = np.linalg.norm(Tb[:3, 3] - Ta[:3, 3])
    n = max(1, int(np.ceil(max(d / mm, rot_angle(Ta[:3, :3], Tb[:3, :3]) / deg))))
    return [interp_T(Ta, Tb, k / n) for k in range(1, n + 1)]


def sample_arc(Ta, Tm, Tb, mm=STEP_MM, deg=STEP_DEG):
    """Poses on the arc through three poses (what C1WC/C2WC run)."""
    try:
        c, nrm, sweep = circle_through(Ta[:3, 3], Tm[:3, 3], Tb[:3, 3])
    except ValueError:
        return sample_line(Ta, Tm, mm, deg) + sample_line(Tm, Tb, mm, deg)
    r = np.linalg.norm(Ta[:3, 3] - c)
    u = unit(Ta[:3, 3] - c)
    v = np.cross(nrm, u)
    am = float(np.degrees(np.arctan2((Tm[:3, 3] - c) @ v, (Tm[:3, 3] - c) @ u)) % 360.0)
    out = []
    for T0, T1, a0, a1 in ((Ta, Tm, 0.0, am), (Tm, Tb, am, sweep)):
        n = max(1, int(np.ceil(max(np.radians(a1 - a0) * r / mm, rot_angle(T0[:3, :3], T1[:3, :3]) / deg))))
        for k in range(1, n + 1):
            T = interp_T(T0, T1, k / n)
            T[:3, 3] = arc_point(Ta[:3, 3], c, nrm, a0 + (a1 - a0) * k / n)
            out.append(T)
    return out


def sample_pass(keys):
    """All poses of a weld pass, including the first."""
    out = [keys[0][1]]
    i = 1
    while i < len(keys):
        kind, T = keys[i]
        if kind == "mid" and i + 1 < len(keys):
            out += sample_arc(keys[i - 1][1], T, keys[i + 1][1])
            i += 2
        else:
            out += sample_line(keys[i - 1][1], T)
            i += 1
    return out


def back(T, d):
    """Pose moved back along its own tool axis."""
    B = T.copy()
    B[:3, 3] = T[:3, 3] - d * T[:3, 2]
    return B


# ---- one setup -------------------------------------------------------------

class Memo:
    """Remembers finished searches, so an edit only re-plans what it touches."""

    def __init__(self, limit=4000):
        self.d, self.limit = {}, limit

    def get(self, key, make):
        if key not in self.d:
            if len(self.d) >= self.limit:
                for k in list(self.d)[: self.limit // 4]:
                    del self.d[k]
            self.d[key] = make()
        return self.d[key]


def near(who, gap, digits=1):
    """'Nozzle overlaps the work by 2.0 mm' or 'Torch body comes within 0.4 mm of the robot's forearm'."""
    a, what = against(who)
    return f"{a} overlaps {what} by {-gap:.{digits}f} mm" if gap < 0 else f"{a} comes within {gap:.1f} mm of {what}"


def _plain(o):
    return np.asarray(o).tolist()


class SetupPlanner:
    def __init__(self, job, setup, model: Model, cell: Cell, work: Work, part_ids, issues, memo: Memo | None = None):
        self.job, self.setup, self.model, self.cell = job, setup, model, cell
        self.work, self.part_ids, self.issues = work, part_ids, issues
        self.memo = memo or Memo()
        self.base_key = json.dumps([model.sha, id(model), job.get("roles"), setup["place"]["pose"]]
                                   + [cell[k] for k in ("robot", "tool", "torch", "motion", "process")], sort_keys=True)
        self.arm = cell.arm
        self.torch = Torch(cell)
        self.T_bp = jobmod.place(setup)
        self.F = jobmod.frame_cad(setup)
        self.Tt_inv = T_inv(cell.T_tool)
        f = self.Tt_inv[:3, 3]
        self.neck = float(np.degrees(np.arctan2(f[1], f[0]))) if np.hypot(f[0], f[1]) > 3 else 0.0
        self.margin = float(cell["robot"]["limit_margin"])
        self.wrist_min = float(cell["robot"]["wrist_min"])
        self.clear = float(cell["torch"]["clearance"])
        self.mot = cell["motion"]

    # -- kinematics helpers --
    def flange(self, Ts):
        return np.einsum("ij,njk,kl->nil", self.T_bp, np.asarray(Ts), self.Tt_inv)

    def joints(self, Ts, wrist, seed=None, weld=False):
        """Joint path for tool poses in part coordinates: (Q, reason)."""
        Tf = self.flange(Ts)
        Q, reach = self.arm.ik_batch(Tf, wrist=wrist)
        if not reach.all():
            return None, "out of reach"
        Qu = self.arm.unwrap(Q, seed)
        if Qu is None:
            return None, "JT4 or JT6 would pass its limit"
        m = self.arm.margins(Qu)
        bad = m.min(1) < self.margin
        if bad.any():
            j = int(m[np.argmax(bad)].argmin()) + 1
            return None, f"JT{j} at its limit"
        if len(Qu) > 1:
            step = np.abs(np.diff(Qu, axis=0)).max(1)
            if step.max() > 40.0:
                return None, "the wrist would flip"
        if weld and np.abs(Qu[:, 4]).min() < self.wrist_min:
            return None, "wrist singularity (JT5 near 0)"
        return Qu, ""

    def clearance(self, Q):
        """Smallest gap of torch and arm along a joint path, and what is closest."""
        links = self.arm.fk_links_batch(Q)
        return self.torch.check(self.work, self.T_bp, links[-1], links)

    # -- torch poses --
    def tool_pose(self, P, w, h):
        """Tool pose with the wire along w and the neck leaning towards h."""
        h = unit(h - (h @ w) * w)
        k = np.cross(w, h)
        c, s = np.cos(np.radians(self.neck)), np.sin(np.radians(self.neck))
        return T_make(np.column_stack([c * h - s * k, s * h + c * k, w]), P)

    def wire(self, f, work, travel):
        out = rot_axis(f.t, work) @ f.out
        return unit(-np.cos(np.radians(travel)) * out + np.sin(np.radians(travel)) * f.t)

    def point(self, f, off):
        return f.P + off[0] * np.cross(f.t, f.out) + off[1] * f.out

    def intervals(self, op, seam: Seam):
        L = seam.length
        a, b = (float(x or 0) for x in op.get("trim") or (0, 0))
        a, b = max(0.0, a), L - max(0.0, b)
        if b - a < 1.0:
            raise CadError("Nothing is left to weld after trimming.")
        st = op.get("stitch")
        if st and st.get("len", 0) > 0:
            ln, gap = float(st["len"]), max(0.0, float(st.get("gap", 0)))
            n = max(1, int((b - a + gap + 1e-6) // (ln + gap)))
            if n == 1:
                return [(a, min(b, a + ln))]
            pitch = (b - a - ln) / (n - 1)      # spread evenly so both ends are welded
            return [(a + i * pitch, a + i * pitch + ln) for i in range(n)]
        return [(a, b)]

    def build_passes(self, op, seam, work, travel, roll, mode, H=None):
        arcs = bool(self.cell["process"]["circular"])
        blend = float(self.mot["corner_blend"])
        off = op.get("offset") or [0, 0]
        whole = seam.closed and not op.get("stitch") and not any(op.get("trim") or [0, 0])
        passes = []
        for a, b in self.intervals(op, seam):
            keys = [(k.kind, k.f) for k in seam.keys(a, b, arcs=arcs, blend=blend)]
            if whole and float(op.get("overlap") or 0) > 0.5:
                extra = seam.keys(0, min(float(op["overlap"]), seam.length / 4), arcs=arcs, blend=blend)
                keys += [(k.kind, k.f) for k in extra[1:]]
            mid = keys[len(keys) // 2][1] if len(keys) > 2 else seam.frame((a + b) / 2)
            w_mid = self.wire(mid, work, travel)
            if mode == "fixed" and H is None:
                H = self.heading(mid.t, w_mid, roll)
            out = []
            for kind, f in keys:
                w = self.wire(f, work, travel)
                h = H if mode == "fixed" else self.heading(f.t, w, roll)
                if np.linalg.norm(h - (h @ w) * w) < 0.25:
                    return None
                out.append((kind, self.tool_pose(self.point(f, off), w, h)))
            passes.append(Pass(out, (a, b)))
        return passes

    @staticmethod
    def heading(t, w, roll):
        """Neck direction: 0 = trailing, 90 = to the side, 180 = leading."""
        b = -t - (-t @ w) * w
        b = unit(b) if np.linalg.norm(b) > 1e-6 else unit(np.cross(w, [0.3, 0.5, 0.8]))
        return np.cos(np.radians(roll)) * b + np.sin(np.radians(roll)) * np.cross(w, b)

    # -- welds --
    def plan_weld(self, op, seed, prefer_wrist) -> WeldPlan:
        core = {k: op.get(k) for k in ("refs", "out", "reverse", "trim", "stitch", "overlap", "work", "travel", "roll",
                                       "wrist", "offset", "schedule")}
        key = ("weld", self.base_key, json.dumps([core, self.cell.schedule(op.get("schedule", 1))], sort_keys=True, default=_plain),
               tuple(np.round(seed, 1)), prefer_wrist)
        wp = copy.copy(self.memo.get(key, lambda: self._plan_weld(op, seed, prefer_wrist)))
        wp.op = op
        return wp

    def _plan_weld(self, op, seed, prefer_wrist) -> WeldPlan:
        refs = op["refs"]
        seam = Seam(self.model, refs, out=op.get("out"), reverse=bool(op.get("reverse")), solids=self.part_ids)
        sch = self.cell.schedule(op.get("schedule", 1))
        if sch is None:
            raise CadError(f"Weld schedule {op.get('schedule')} does not exist.")
        work = float(op["work"] if op.get("work") is not None else sch.get("work", 0))
        travel = float(op["travel"] if op.get("travel") is not None else sch.get("travel", 0))
        rolls = [float(op["roll"])] if op.get("roll") is not None else list(np.arange(0, 360, 15.0))
        wrists = [int(op["wrist"])] if op.get("wrist") in (1, -1) else [-1, 1]
        straight = all(p.edge.kind == "line" for p in seam.pieces) and len(seam.pieces) == 1
        modes = ["fixed"] if straight else ["fixed", "follow"]
        # nominal torch angles first; lean the torch a little only if that is not enough
        free_w, free_t = op.get("work") is None, op.get("travel") is None
        lim = float(self.cell["torch"].get("max_tilt", 20.0))
        tilts = [(0.0, 0.0)]
        for d in np.arange(10.0, lim + 1e-6, 10.0):
            tilts += [(x, 0.0) for x in (d, -d) if free_w] + [(0.0, x) for x in (d, -d) if free_t]
        wp = WeldPlan(op, seam, [])
        wp.stats["position"] = self.position(seam)
        why, best = {}, None
        for dw, dt in tilts:
            cands = self.candidates(op, seam, work + dw, travel + dt, rolls, modes, wrists, seed, prefer_wrist, why)
            found = None
            for c in cands[:16 if (dw, dt) == (0.0, 0.0) else 8]:
                Q = c[5]
                gap, who = self.clearance(Q[::4] if len(Q) > 40 else Q)    # a coarse look rejects most of them
                if len(Q) > 40 and gap.min() >= self.clear:
                    gap, who = self.clearance(Q)
                k = int(gap.argmin())
                g = float(gap[k])
                part = float(np.mean(gap >= self.clear))   # share of the path that is clear
                if found is None or (g >= self.clear, part, g) > found[0]:
                    found = ((g >= self.clear, part, g), (g, c, gap, who[k], dw, dt))
                if g >= self.clear:
                    break
            if found is None:
                continue
            # leaning the torch is only worth it when it solves the problem
            if best is None or found[0][0]:
                best = found[1]
            if best[0] >= self.clear:
                break
        if best is None:
            # keep something to draw, with the reason
            wp.passes = self.build_passes(op, seam, work, travel, rolls[0], "follow") or []
            wp.roll, wp.mode = rolls[0], "follow"
            wp.stats["reason"] = max(why, key=why.get) if why else "no torch pose found"
            return wp
        g, (cost, roll, mode, wr, passes, Q, marks), gaps, who, dw, dt = best
        if len(gaps) != len(Q):             # only looked at coarsely so far
            gaps, names = self.clearance(Q)
            g, who = float(gaps.min()), names[int(gaps.argmin())]
        wp.passes, wp.roll, wp.mode, wp.wrist, wp.Q = passes, roll, mode, wr, Q
        wp.q_in, wp.q_out, wp.gap, wp.who, wp.ok = Q[0], Q[-1], g, who, True
        m = self.arm.margins(Q)
        wp.stats.update(cost=float(cost), limit=float(m.min()), limit_joint=int(m.min(0).argmin()) + 1,
                        jt5=float(np.abs(Q[:, 4]).min()), work=work + dw, travel=travel + dt, tilt=(dw, dt))
        if g < self.clear:
            wp.stats["clear"] = self.clear_range(passes, gaps, marks)
        self.check_speed(wp, sch, marks)
        return wp

    def candidates(self, op, seam, work, travel, rolls, modes, wrists, seed, prefer_wrist, why):
        """Every roll/wrist choice the arm can run, cheapest first."""
        ap, re_, near = (float(self.mot[k]) for k in ("approach", "retract", "near"))
        out = []
        for mode in modes:
            for roll in rolls:
                passes = self.build_passes(op, seam, work, travel, roll, mode)
                if passes is None:
                    why["torch heading undefined on this seam"] = why.get("torch heading undefined on this seam", 0) + 1
                    continue
                path, marks = [], []
                for i, ps in enumerate(passes):
                    pts = sample_pass(ps.keys)
                    lead = ap if i == 0 else min(near * 2, ap)
                    tail = re_ if i == len(passes) - 1 else min(near * 2, re_)
                    first = [back(pts[0], lead)] + sample_line(back(pts[0], lead), pts[0], 5.0)
                    if path:        # the hop from the last stitch to this one
                        path += sample_line(path[-1], first[0], 8.0)
                    n0 = len(path) + len(first) - 1
                    path += first[:-1] + pts
                    marks.append((n0, n0 + len(pts)))
                    path += sample_line(pts[-1], back(pts[-1], tail), 5.0)
                for wr in wrists:
                    Q, reason = self.joints(path, wr, seed, weld=True)
                    if Q is None:
                        why[reason] = why.get(reason, 0) + 1
                        continue
                    out.append((self.cost(Q, seed, wr, prefer_wrist), roll, mode, wr, passes, Q, marks))
        out.sort(key=lambda c: c[0])
        return out

    def cost(self, Q, seed, wrist, prefer):
        m = self.arm.margins(Q).min()
        c = 2.0 * max(0.0, 20.0 - m) + 1.0 * max(0.0, 25.0 - np.abs(Q[:, 4]).min())
        c += 0.12 * np.abs(Q[:, 3]).max() + 0.04 * np.abs(Q[:, 5]).max() + 0.05 * np.abs(Q[:, 0]).max()
        if seed is not None:
            c += 0.06 * np.abs(Q[0] - seed).max()
        if prefer is not None and wrist != prefer:
            c += 25.0
        return float(c)

    def clear_range(self, passes, gaps, marks):
        """Part of a single-pass weld where the torch is clear (mm from start and end of the seam)."""
        if len(passes) != 1:
            return None
        a, b = marks[0]
        ok = gaps[a:b] >= self.clear
        if not ok.any() or ok.all():
            return None
        n = len(ok)
        first, last = int(np.argmax(ok)), n - 1 - int(np.argmax(ok[::-1]))
        if not ok[first:last + 1].all():
            return None
        Sa, Sb = passes[0].S
        L = Sb - Sa
        t0 = np.ceil((first / (n - 1) * L) * 2) / 2 if first else 0.0
        t1 = np.ceil(((n - 1 - last) / (n - 1) * L) * 2) / 2 if last < n - 1 else 0.0
        return [float(t0), float(t1)] if L - t0 - t1 > 5 else None

    def check_speed(self, wp, sch, marks):
        v = float(sch["speed"]) * 10.0 / 60.0  # mm/s
        worst = 0.0
        for (a, b), ps in zip(marks, wp.passes):
            pts = np.array([T[:3, 3] for T in sample_pass(ps.keys)])
            if len(pts) < 2:
                continue
            dt = np.linalg.norm(np.diff(pts, axis=0), axis=1) / max(v, 1e-6)
            dq = np.abs(np.diff(wp.Q[a:b], axis=0))
            ok = dt > 1e-6
            if ok.any():
                worst = max(worst, float((dq[ok] / dt[ok][:, None] / np.array(self.arm.vmax)).max()))
        wp.stats["speed_use"] = worst

    # -- air moves --
    def joint_leg(self, qa, qb):
        n = max(2, int(np.ceil(np.abs(qb - qa).max() / 2.0)))
        return qa + (qb - qa) * np.linspace(0, 1, n + 1)[:, None]

    def leg_gap(self, Q):
        gap, who = self.clearance(Q)
        k = int(gap.argmin())
        return float(gap[k]), who[k]

    def linear_leg(self, Ta, Tb, wrist, seed):
        """Joint path of a straight move that starts at joints seed; None if it cannot be run."""
        Q = self.joints([Ta] + sample_line(Ta, Tb, 8.0, 4.0), wrist, seed)[0]
        # a straight move keeps the arm configuration it starts with
        return None if Q is None or np.abs(Q[0] - seed).max() > 2.0 else Q

    def pose_of(self, q):
        """Tool pose in part coordinates for joints."""
        return T_inv(self.T_bp) @ self.arm.fk(q) @ self.cell.T_tool

    def shifted(self, T, how, d):
        """Pose moved up, back along the torch, or towards the robot (part coordinates)."""
        S = T.copy()
        R = T_inv(self.T_bp)[:3, :3]
        if how == "up":
            S[:3, 3] = T[:3, 3] + d * (R @ [0, 0, 1.0])
        elif how == "back":
            S[:3, 3] = T[:3, 3] - d * T[:3, 2]
        else:
            p = (self.T_bp @ T)[:3, 3]
            n = np.hypot(p[0], p[1])
            S[:3, 3] = T[:3, 3] + d * (R @ (np.array([-p[0], -p[1], 0.0]) / n if n > 1 else np.zeros(3)))
        return S

    WAYS = [[], [("up", 120)], [("back", 120)], [("robot", 150)], [("back", 60), ("up", 250)], [("up", 280)], [("back", 280)],
            [("robot", 350)], [("back", 150), ("robot", 300)], [("up", 300), ("robot", 300)], [("back", 100), ("up", 500)]]

    def ways_out(self, q, wrist):
        """Short straight moves away from a weld: [(number, gap, who, [(T, joints)...])]"""
        out = []
        T0 = self.pose_of(q)
        for k, way in enumerate(self.WAYS):
            T, cur, pts, gap, who = T0, q, [], np.inf, ""
            for how, d in way:
                B = self.shifted(T, how, d)
                Q = self.linear_leg(T, B, wrist, cur)
                if Q is None:
                    pts = None
                    break
                g, w = self.leg_gap(Q)
                if g < gap:
                    gap, who = g, w
                pts.append((B, Q[-1]))
                T, cur = B, Q[-1]
            if pts is not None:
                out.append((k, gap, who, pts))
        return out

    def route(self, q0, w0, q1, w1):
        """Safe way from joints q0 to q1: (list of Via before the goal, gap, who)."""
        key = ("route", self.base_key, tuple(np.round(q0, 2)), w0, tuple(np.round(q1, 2)), w1)
        return self.memo.get(key, lambda: self._route(q0, w0, q1, w1))

    def arrive(self, T, wrist, q):
        """Joints the controller ends up with on a joint move from q to a pose (nearest turn)."""
        Q, _ = self.joints([T], wrist, q)
        return None if Q is None else Q[0]

    def _route(self, q0, w0, q1, w1, allow_home=True):
        need = max(self.clear, 5.0)
        home = self.cell.home
        at_home = [np.allclose(q, home, atol=1e-6) for q in (q0, q1)]
        best = None

        def consider(vias, gap, who):
            nonlocal best
            if best is None or gap > best[1]:
                best = (vias, gap, who)
            return gap >= need

        T1 = self.pose_of(q1)
        same = lambda a, b: a is not None and np.abs(a - b).max() < 1.0
        hits = lambda q: at_home[1] or same(self.arrive(T1, w1, q), q1)   # home is given in joints
        if hits(q0) and consider([], *self.leg_gap(self.joint_leg(q0, q1))):
            return best
        stay = [(0, np.inf, "", [])]
        A = stay if at_home[0] else self.ways_out(q0, w0)
        B = stay if at_home[1] else self.ways_out(q1, w1)

        def vias_for(a, b, middle=()):
            v = [Via(T, "L", w0) for T, _ in a[3]] + list(middle)
            if b[3]:
                back_ = [T for T, _ in b[3]][::-1]
                v.append(Via(back_[0], "J", w1))
                v += [Via(T, "L", w1) for T in back_[1:]] + [Via(T1, "L", w1)]
            return v

        end = lambda x, q: x[3][-1][1] if x[3] else q

        def lands(b, q):
            """Does a joint move from q arrive at the far end of b with the planned turn?"""
            if at_home[1]:
                return True
            return same(self.arrive(b[3][-1][0], w1, q), b[3][-1][1]) if b[3] else hits(q)

        pairs = sorted(((a, b) for a in A for b in B if min(a[1], b[1]) >= need), key=lambda ab: ab[0][0] + ab[1][0])
        tried = 0
        for a, b in pairs:
            if not lands(b, end(a, q0)):
                continue
            tried += 1
            if tried > 60:
                break
            g, w = self.leg_gap(self.joint_leg(end(a, q0), end(b, q1)))
            if consider(vias_for(a, b), min(g, a[1], b[1]), w if g <= min(a[1], b[1]) else a[2] if a[1] < b[1] else b[2]):
                return best
        if allow_home and not any(at_home):
            hv = Via(self.pose_of(home), "J", None, home=True)
            ins, outs = [], []
            for lst, q, res, leaving in ((A, q0, ins, False), (B, q1, outs, True)):
                for x in sorted(lst, key=lambda x: x[0]):
                    if x[1] < need or (leaving and not lands(x, home)):
                        continue
                    g, w = self.leg_gap(self.joint_leg(end(x, q), home))
                    res.append((min(g, x[1]), w, x))
                    if g >= need:
                        break
            if ins and outs:
                i, o = max(ins, key=lambda r: r[0]), max(outs, key=lambda r: r[0])
                g, w = min((i[0], i[1]), (o[0], o[1]), key=lambda r: r[0])
                v = [Via(T, "L", w0) for T, _ in i[2][3]] + [hv] + vias_for((0, np.inf, "", []), o[2])
                consider(v, g, w)
        if best is None:
            # no way arrives with the right wrist turn: report it as blocked
            w = max((x for x in A + B if x[3]), key=lambda x: x[1], default=(0, 0.0, "Torch", []))
            best = ([], min(0.0, w[1]), w[2] or "Torch")
        return best

    # -- whole setup --
    def run(self) -> SetupPlan:
        sp = SetupPlan(self.setup, self.F, self.T_bp)
        home = self.cell.home
        home_wrist = -1 if home[4] < 0 else 1
        q, wrist, pw = home, home_wrist, None
        ops = [o for o in self.setup["ops"] if o.get("on", True)]
        manual = False
        pending: list = []

        def weld(o, seed):
            """Plan for a weld step, or None with the reason in the checks."""
            if o.get("lost"):
                return None, "Its edge no longer exists in the drawing. Pick it again."
            try:
                return self.plan_weld(o, seed, pw), ""
            except CadError as e:
                return None, str(e)

        for i, o in enumerate(ops):
            if o["type"] in ("pause", "as"):
                pending.append((o["type"], o))
                continue
            if o["type"] == "via":
                nxt = next((x for x in ops[i + 1:] if x["type"] == "weld"), None)
                ahead = weld(nxt, q)[0] if nxt else None
                last = next((w for k, w in reversed(sp.items) if k == "weld"), None)
                v = self.plan_via(o, ahead if ahead is not None and ahead.ok else None, last, wrist, q)
                if v is None:
                    continue
                via, q_new = v
                sp.items += pending
                pending = []
                self.check_manual_leg(o, q, q_new, via)
                sp.items.append(("via", via))
                q, wrist, manual = q_new, via.wrist, True
                continue
            wp, err = weld(o, q)
            if wp is None:
                self.say("error", o["id"], err)
                continue
            if not wp.ok:
                self.report_weld(o, wp)
                continue
            if manual:
                vias, (g, who) = [], self.leg_gap(self.joint_leg(q, wp.q_in))
                if g < self.clear:
                    a, what = against(who)
                    self.say("error", o["id"], f"{a} hits {what} on the way from your last waypoint "
                                               f"({-g:.0f} mm overlap). Add or move a waypoint.")
            else:
                vias, g, who = self.route(q, wrist, wp.q_in, wp.wrist)
                if g < self.clear:
                    # start this weld fresh from home instead: other wrist turns become possible
                    w2, _ = weld(o, home)
                    if w2 is not None and w2.ok and w2.gap >= min(wp.gap, self.clear):
                        v1, g1, who1 = self.route(q, wrist, home, home_wrist)
                        v2, g2, who2 = self.route(home, home_wrist, w2.q_in, w2.wrist)
                        if min(g1, g2) > g:
                            wp, g, who = w2, min(g1, g2), who1 if g1 < g2 else who2
                            vias = v1 + [Via(self.pose_of(home), "J", None, home=True)] + v2
                sp.items += [("via", v) for v in vias]
            self.report_weld(o, wp)
            if not manual and g < self.clear and wp.gap >= -0.2:    # otherwise the weld itself has to be fixed first
                self.say("error", o["id"], f"No clear way to this weld was found: {near(who, g, 0)}. Add a waypoint before it.")
            sp.items += pending
            pending = []
            sp.items.append(("weld", wp))
            q, wrist, pw, manual = wp.q_out, wp.wrist, wp.wrist, False
        sp.items += pending
        if manual:
            g, who = self.leg_gap(self.joint_leg(q, home))
            if g < self.clear:
                a, what = against(who)
                self.say("error", self.setup["id"], f"{a} hits {what} on the way home. Add a waypoint at the end.")
        elif any(k == "weld" for k, _ in sp.items):
            vias, g, who = self.route(q, wrist, home, home_wrist)
            if g < self.clear:
                self.say("error", self.setup["id"], f"No clear way back to home was found ({against(who)[0]}). "
                                                    "Add a waypoint at the end.")
            sp.items += [("via", v) for v in vias]
        return sp

    def plan_via(self, o, ahead, last, wrist, q):
        """A waypoint set by the operator.  ahead / last are the welds after and before it."""
        base = None
        if o.get("dir"):
            w = unit(o["dir"])
        else:
            # same torch orientation as the next weld, else the previous one
            base = ahead.passes[0].keys[0][1] if ahead else last.passes[-1].keys[-1][1] if last else None
            w = base[:3, 2] if base is not None else T_inv(self.T_bp)[:3, :3] @ np.array([0, 0, -1.0])
        best = None
        P = np.array(o["pos"], float)
        options = []
        if base is not None:
            options.append(T_make(base[:3, :3], P))
        ref_dir = np.array([0.0, 0, 1.0]) if abs(w[2]) < 0.9 else np.array([1.0, 0, 0])
        h0 = unit(ref_dir - (ref_dir @ w) * w)
        options += [self.tool_pose(P, w, rot_axis(w, a) @ h0) for a in np.arange(0, 360, 20.0)]
        for k, T in enumerate(options):
            # only a joint move can change the wrist configuration
            for wr in ((wrist,) if o.get("motion") == "L" else (wrist, -wrist)):
                Q, _ = self.joints([T], wr, q)
                if Q is None:
                    continue
                c = np.abs(Q[0] - q).max() + (0 if wr == wrist else 60) - (1000 if base is not None and k == 0 else 0)
                if best is None or c < best[0]:
                    best = (c, T, wr, Q[0])
            if best is not None and base is not None and k == 0:
                break
        if best is None:
            self.say("error", o["id"], "The robot cannot reach this waypoint. Move it, or move the part in Setup.")
            return None
        _, T, wr, qn = best
        return Via(T, o.get("motion", "J"), wr, auto=False, name=o.get("name", "")), qn

    def check_manual_leg(self, o, q, qn, via):
        if via.motion == "L":
            Q = self.linear_leg(self.pose_of(q), via.T, via.wrist, q)
            if Q is None:
                self.say("error", o["id"], "The robot cannot run this waypoint in a straight line. Use joint motion.")
                return
        else:
            Q = self.joint_leg(q, qn)
        g, who = self.leg_gap(Q)
        if g < self.clear:
            self.say("error", o["id"], f"On the way to this waypoint: {near(who, g, 0)}.")
        if np.abs(Q[-1] - Q[0]).max() > 170:
            self.say("warn", o["id"], "A joint turns more than 170 degrees on this move.")

    # -- messages --
    def say(self, level, where, text, fix=None):
        self.issues.append(Issue(level, where, text, fix))

    def position(self, seam):
        """Welding position with the part where it is now."""
        up = T_inv(self.T_bp)[:3, :3] @ np.array([0, 0, 1.0])
        o, t = float(seam.out_mid @ up), abs(float(seam.mid_frame.t @ up))
        if o < -0.3:
            return "overhead"
        if t > 0.7:
            return "vertical"
        return "flat" if o > 0.85 else "horizontal"

    def report_weld(self, o, wp: WeldPlan):
        if not wp.ok:
            self.say("error", o["id"], f"The robot cannot run this weld: {wp.stats.get('reason')}. "
                     "Move the part (Setup), turn the positioner, or change the torch angles.")
            return
        if wp.gap < self.clear:
            lvl = "error" if wp.gap < -0.2 else "warn"
            fix = None
            tip = "Change the torch angles, trim the ends, or split the weld."
            if wp.stats.get("clear"):
                a, b = wp.stats["clear"]
                fix = {"kind": "trim", "trim": [a, b]}
                tip = f"It is clear if you trim {a:g} mm at the start and {b:g} mm at the end."
            self.say(lvl, o["id"], f"{near(wp.who, wp.gap)}. {tip}", fix)
        dw, dt = wp.stats.get("tilt", (0, 0))
        if dw or dt:
            what = f"work angle by {dw:+g}" if dw else f"travel angle by {dt:+g}"
            self.say("info", o["id"], f"The torch {what} degrees from the schedule, to reach the seam and stay clear.")
        if wp.stats.get("position") == "overhead":
            self.say("warn", o["id"], "This weld is overhead with the part in this position. Turn the part if you can.")
        if wp.stats.get("speed_use", 0) > 0.8:
            self.say("warn", o["id"], f"A joint would need {wp.stats['speed_use'] * 100:.0f}% of its top speed to keep "
                                      "the weld speed. Lower the speed or round the corner less sharply.")
        if wp.stats["limit"] < self.margin + 2:
            self.say("warn", o["id"], f"JT{wp.stats['limit_joint']} gets within {wp.stats['limit']:.0f} degrees of its limit.")


def make_plan(job: dict, model: Model, cell: Cell, memo: Memo | None = None) -> Plan:
    memo = memo or Memo()
    issues: list[Issue] = []
    for t in cell.problems():
        issues.append(Issue("error", "", t))
    part, obst = jobmod.solids_by_role(job, model)
    work = memo.get(("work", id(model), model.sha, tuple(sorted(obst))), lambda: Work(model.triangles(obst)))
    setups = []
    if not any(o["type"] == "weld" for s in job["setups"] for o in s["ops"]):
        issues.append(Issue("info", "", "No welds yet. Add joints from the list or click edges on the part."))
    for st in job["setups"]:
        try:
            sp = SetupPlanner(job, st, model, cell, work, part, issues, memo).run()
        except CadError as e:
            issues.append(Issue("error", st["id"], str(e)))
            continue
        setups.append(sp)
        pts = [T[:3, 3] for k, w in sp.items if k == "weld" for ps in w.passes for _, T in ps.keys]
        if pts and not jobmod.reuses(st):
            err = jobmod.reference_error(st, np.array(pts))
            if err > 2.5:
                issues.append(Issue("warn", st["id"], f"The reference corners are close together: a 1 mm error while teaching "
                                                      f"them moves a weld by up to {err:.1f} mm. Pick corners further apart."))
        reuse, var = jobmod.reuses(st), st["frame"].get("var")
        bad = jobmod.frame_problem(job, st)
        if bad:
            issues.append(Issue("error", st["id"], bad))
        if not st["frame"].get("confirmed"):
            issues.append(Issue("warn", st["id"], f"Confirm O, X, Y: they must be where the corners touched for {var} were, also in height. "
                                "Then tick the box under Position."
                                if reuse else "Confirm the three reference corners O, X, Y: they must be corners you can touch "
                                              "with the wire tip. Then tick the box under Position."))
        if reuse and not bad and cell.n_ext and not jobmod.frame_source(st):
            issues.append(Issue("warn", st["id"], f"Nothing on the controller tells where the track and positioners stood when "
                                                  f"{var} was taught. Make sure they stand there again."))
        if not st["place"].get("measured"):
            issues.append(Issue("warn", st["id"], "The part position is an estimate, so reach and clearance are too. " +
                                (f"Type in the values POINT {var} shows." if reuse else
                                 "After teaching the frame, type in the values the controller shows.")))
    if not cell["tool"].get("confirmed"):
        issues.append(Issue("warn", "cell", "TOOL is an estimate. Enter the controller's own TOOL values in Cell settings. "
                                            "The program stops itself if they do not match."))
    if not (cell["robot"].get("limits") or {}).get("confirmed"):
        issues.append(Issue("info", "cell", "Joint limits are the BA006L manual's. The controller's own (ULIMIT, LLIMIT) may be narrower; "
                                            "enter them in Cell settings."))
    if cell["torch"]["sensor"]["on"] and not int(cell["process"].get("sensor_signal") or 0):
        issues.append(Issue("warn", "cell", "The sensor arm is fitted but no output lifts it. Lift it by hand before every run, "
                                            "or set the sensor arm output under Process."))
    if int(cell["process"].get("sensor_signal") or 0) and not cell["torch"]["sensor"]["on"]:
        issues.append(Issue("warn", "cell", "An output lifts the sensor arm, but its shape is not checked for clearance. "
                                            "Tick Sensor arm fitted under TOOL and torch."))
    if not cell["robot"].get("model_checked"):
        issues.append(Issue("info", "cell", "Robot model not yet checked against the real arm (WHERE test in Cell settings)."))
    used = {o.get("schedule") for s in job["setups"] for o in s["ops"] if o["type"] == "weld" and o.get("on", True)}
    for s in cell["schedules"]:
        if s["no"] in used and not s.get("qualified"):
            issues.append(Issue("warn", "cell", f"Weld schedule {s['no']} ({s['name']}) holds starting values only. "
                                                "Prove it on scrap, then tick Qualified."))
    return Plan(job, cell, setups, issues)
