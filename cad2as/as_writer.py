"""Write a plan as a Kawasaki AS file (E/F controllers, arc welding software).

Rules the output follows, with the manual they come from:

* Names are at most 15 characters.  LOAD refuses to overwrite programs but silently
  overwrites variables, so every name starts with the job id and nothing taught on the
  robot (reference points, work frames) is ever part of the file.  (90209-1022, 3.4 and 5-34)
* Poses must be defined before the motion that uses them starts, so all poses are data
  (.TRANS), never assigned between moves.  (90209-1022, 4.5.4.2)
* A pose of a robot with more than six axes also holds JT7 and up.  The rightmost variable
  of a compound pose decides those values, so every pose point is given the present
  values of the external axes before anything moves.  (90209-1022, 3.5.3)
* LWS ... LWC/C1WC/C2WC ... LWE/C2WE with nothing but weld moves in between.  (90209-1023, 1.0)
"""

from __future__ import annotations

import datetime
import hashlib
import re

import numpy as np

from . import __version__
from . import job as jobmod
from .cad import CadError
from .geom import T_inv, xyzoat_from_T
from .plan import Plan, SetupPlan, WeldPlan


def ascii_text(s, limit=70) -> str:
    """Text that is safe inside AS comments and strings."""
    s = re.sub(r"\s+", " ", str(s or "")).encode("ascii", "replace").decode()
    return s.replace('"', "'").replace(";", ",")[:limit].strip()


def num(x, d=3) -> str:
    s = f"{float(x):.{d}f}"
    return s if float(s) != 0 else f"{0:.{d}f}"


def short(x) -> str:
    """Number without trailing zeros, for instructions."""
    s = f"{float(x):.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def signed(x) -> str:
    """Number that can follow a minus sign."""
    return short(x) if x >= 0 else f"({short(x)})"


def frame_signature(setup) -> int:
    """Six-digit number that changes when the reference corners of a setup change."""
    f = setup["frame"]
    txt = ",".join(f"{float(v):.3f}" for p in (f["o"], f["x"], f["y"]) for v in p)
    return 100000 + int(hashlib.sha256(txt.encode()).hexdigest(), 16) % 900000


class Writer:
    def __init__(self, plan: Plan, now: datetime.datetime | None = None):
        self.plan, self.job, self.cell = plan, plan.job, plan.cell
        self.id = jobmod.clean_id(self.job["id"])
        self.now = now or datetime.datetime.now()
        self.trans: list[tuple[str, list]] = []
        self.programs: list[tuple[str, list[str]]] = []
        self.n_ext = self.cell.n_ext
        self.mot, self.proc = self.cell["motion"], self.cell["process"]
        self.sig = int(self.proc.get("signal_on") or 0) if self.proc["kind"] == "signal" else 0
        self.sensor = int(self.proc.get("sensor_signal") or 0)
        self.map: list[dict] = []      # where each weld and waypoint ended up, for the app

    # ---- small helpers ---------------------------------------------------
    def name(self, tail):
        n = f"{self.id}.{tail}"
        if len(n) > 15:
            raise CadError(f"Name {n} is longer than 15 characters. Use a shorter job id.")
        return n

    def ext_values(self, setup):
        e = setup.get("ext") or {}
        if e.get("mode") == "set":
            v = [float(x or 0) for x in (e.get("values") or [])][: self.n_ext]
            return v + [0.0] * (self.n_ext - len(v))
        return [0.0] * self.n_ext

    def holds(self, setup):
        return self.n_ext > 0 and (setup.get("ext") or {}).get("mode", "hold") != "set"

    def ext_tol(self, k):
        """How far JT(7+k) may be from where the corners were touched (0.05 deg is 1 mm at 1.1 m)."""
        e = self.cell["ext"][k] if k < len(self.cell["ext"]) else {}
        return 0.5 if e.get("unit") == "mm" else 0.05

    def watched(self, setup):
        """External axes (0 = JT7) that must stand where they were when the corners were touched."""
        skip = (setup.get("ext") or {}).get("ignore") or [] if self.holds(setup) else []
        return [k for k in range(self.n_ext) if 7 + k not in skip]

    def add_pose(self, name, T, setup=None):
        ext = self.ext_values(setup) if setup is not None else [0.0] * self.n_ext
        self.trans.append((name, xyzoat_from_T(T) + ext))

    def ppoint(self, q, setup):
        vals = [short(x) for x in q]
        if self.n_ext:
            if self.holds(setup):
                vals += [f"{self.name('x')}[{7 + k}]" for k in range(self.n_ext)]
            else:
                vals += [short(v) for v in self.ext_values(setup)]
        return f"#PPOINT({','.join(vals)})"

    def program(self, name, lines):
        self.programs.append((name, lines))

    # ---- whole file -------------------------------------------------------
    def write(self) -> str:
        if not self.plan.setups or not any(k == "weld" for s in self.plan.setups for k, _ in s.items):
            raise CadError("There is nothing to weld yet.")
        for sp in self.plan.setups:
            bad = jobmod.frame_problem(self.job, sp.setup)
            if sp.items and bad:
                raise CadError(f"{sp.setup['name']}: {bad}")
        welds = [w for s in self.plan.setups for k, w in s.items if k == "weld"]
        self.add_pose(self.name("tool"), self.cell.T_tool)
        lev = np.eye(4)
        lev[:3, 3] = [100, 0, 100]
        self.add_pose(self.name("lev"), lev)
        bodies = []
        n = 0
        for i, sp in enumerate(self.plan.setups, 1):
            if not sp.items:
                continue
            bodies.append((i, sp))
            for kind, w in sp.items:
                if kind == "weld":
                    n += 1
                    self.weld_program(n, i, sp, w)
        weld_programs, self.programs = self.programs, []
        self.main_programs(bodies, welds)
        self.programs += weld_programs
        return self.render()

    def render(self) -> str:
        out = []
        for name, lines in self.programs:
            out.append(f".PROGRAM {name}()")
            out += lines
            out.append(".END")
        out.append(".TRANS")
        for name, v in self.trans:
            out.append(name + " " + " ".join(num(x) for x in v))
        out.append(".END")
        return "\r\n".join(out) + "\r\n"

    def header(self, bodies):
        j, m = self.job, self.job.get("model") or {}
        all_names = [n for n, _ in self._program_names()]
        L = ["; " + "-" * 60,
             f"; {self.id}  {ascii_text(j.get('title'))}",
             f"; drawing  {ascii_text(m.get('name'))}  {str(m.get('sha', ''))[:12]}",
             f"; written  {self.now:%Y-%m-%d %H:%M}  cad2as {__version__}",
             f"; robot    {self.cell['robot']['model']}  {self.cell.axes} axes  AS for E/F controller",
             ";",
             "; BEFORE THE FIRST RUN",
             "; 1 TOOL must be the wire tip with +Z along the wire",
             ";   planned TOOL: " + " ".join(short(x) for x in self.cell["tool"]["xyzoat"])]
        steps = []
        touched = [(i, sp) for i, sp in bodies if not self.reuses(sp.setup)]
        for i, sp in bodies:
            name, f = ascii_text(sp.setup["name"], 44), sp.setup["frame"]
            if self.reuses(sp.setup):
                steps.append([f"{name}: no touching, uses {f['var']} (same stops,",
                              "  track and positioners where they were then)"])
                continue
            o, x, y = (self.name(f"{c}{i}") for c in "oxy")
            xyz = lambda p: " ".join(short(v) for v in p)
            steps.append([f"{name}: touch with the wire tip, HERE", f"  HERE {o}   drawing {xyz(f['o'])}",
                          f"  HERE {x}   drawing {xyz(f['x'])}", f"  HERE {y}   drawing {xyz(f['y'])}"])
        if touched:
            steps.append([f"run {self.name('cal')} and check the printed distances"])
        steps.append([f"run {self.name('prf')} slowly: nothing on, {short(self.mot['proof_offset'])} mm off the seams",
                      "  (every run starts with a joint move to the home pose)"])
        if self.sig:
            steps += [[f"run {self.name('off')}: on the seams, output {self.sig} stays off"],
                      [f"run {self.id}: output {self.sig} comes on at every weld.",
                       "  WELD ON/OFF on the pendant does not block an output"]]
        elif self.proc["kind"] == "arc":
            steps.append([f"run {self.id} with WELD OFF, then weld"])
        else:
            steps.append([f"run {self.id}: motion only, nothing is switched on"])
        for k, lines in enumerate(steps, 2):
            L += [f"; {k} {lines[0]}"] + [f"; {x}" for x in lines[1:]]
        L += [";", "; To load a newer version first delete the programs only:"]
        line = "; DELETE/P "
        for a in all_names:
            if len(line) + len(a) > 68:
                L.append(line.rstrip(","))
                line = "; DELETE/P "
            line += a + ","
        L.append(line.rstrip(","))
        L += ["; Never use DELETE without /P: it also erases the taught points.", "; " + "-" * 60]
        return L

    def _program_names(self):
        n = sum(1 for s in self.plan.setups for k, _ in s.items if k == "weld")
        names = [self.id] + [self.name(t) for t in ("prf", *(["off"] if self.sig else []), "run", "cal", "init")]
        names += [self.name(f"chk{i}") for i, s in enumerate(self.plan.setups, 1) if s.items]
        names += [self.name(f"w{k}") for k in range(1, n + 1)]
        return [(x, None) for x in names]

    def reuses(self, setup):
        return jobmod.reuses(setup)

    def frame_var(self, setup, i):
        return self.name(f"wf{i}")

    # ---- fixed programs ----------------------------------------------------
    def main_programs(self, bodies, welds):
        id_, dry = self.id, self.name("dry")
        self.program(id_, self.header(bodies) + [f"  {dry} = 0", f"  CALL {self.name('run')}"])
        # dry stays set afterwards: a single weld started later only repeats what was proven
        self.program(self.name("prf"), [f"; proof run: every weld is followed {short(self.mot['proof_offset'])} mm off, nothing on",
                                        f"  {dry} = 1", f"  CALL {self.name('run')}"])
        if self.sig:
            self.program(self.name("off"), [f"; on the seams, output {self.sig} stays off",
                                            f"  {dry} = 2", f"  CALL {self.name('run')}"])
        self.program(self.name("run"), self.run_lines(bodies))
        self.program(self.name("cal"), self.cal_lines(bodies))
        self.program(self.name("init"), self.init_lines(welds))
        for i, sp in bodies:
            self.program(self.name(f"chk{i}"), self.check_lines(i, sp))

    def init_lines(self, welds):
        ta, tb, tc, lev, tool = (self.name(x) for x in ("ta", "tb", "tc", "lev", "tool"))
        L = ["; stops if the active TOOL is not the planned one, then sets the weld conditions",
             f"  POINT {ta} = TOOL",
             f"  POINT {tb} = {ta}+{lev}",
             f"  POINT {tc} = {tool}+{lev}",
             f"  IF DISTANCE({tb},{tc})>{short(self.cell['tool']['tol'])} THEN",
             f'    TYPE "{self.id} STOP: active TOOL is not the planned TOOL"',
             "    HALT",
             "  END"]
        if self.proc["kind"] == "arc":
            if self.proc.get("arc_at_start") == "off":
                L.append("  ARC OFF")
            used = sorted({int(w.op.get("schedule", 1)) for w in welds})
            for no in used:
                s = self.cell.schedule(no)
                L.append(f"; schedule {no}: {ascii_text(s['name'], 40)}")
                L.append(f"  W1SET {no} = {short(s['speed'])},{short(s['amps'])},{short(s['volts'])},"
                         f"{short(s['weave_mm'])},{short(s['weave_hz'])},0")
                L.append(f"  W2SET {no} = {short(s['crater_s'])},{short(s['crater_a'])},{short(s['crater_v'])}")
        if self.sig:
            L += [f"; output {self.sig} goes off whenever the program stops (hold, error, emergency stop)",
                  f"  SIGNAL -{self.sig}", f"  RUNMASK {self.sig},1"]
        if self.sensor:
            L += ["; sensor arm up (output off) before anything moves", f"  IF SIG({self.sensor}) THEN"] + \
                 ["  " + x for x in self.sensor_up()] + ["  END"]
        return L

    def sensor_up(self):
        # StellarSensorArm.ino: 50 ms filter + MOVE_TIME_MS 1200
        return [f"  SIGNAL -{self.sensor}", "  TWAIT 1.5"]

    def check_lines(self, i, sp: SetupPlan):
        st = sp.setup
        wf = self.frame_var(st, i)
        src = jobmod.frame_source(st)
        if self.reuses(st):
            L = [f"; setup {i} uses a frame taught before"]
            if src:
                L += [f"  IF {src[0]}.sig{src[1]}==0 THEN",
                      f'    TYPE "{self.id} STOP: touch the corners of {src[0]} and run {src[0]}.cal"',
                      "    HALT", "  END"]
            L.append(f"  POINT {wf} = {st['frame']['var']}")
        else:
            L = [f"; setup {i}: stops unless its frame was taught for exactly these corners",
                 f"  IF {self.name(f'sig{i}')}<>{frame_signature(st)} THEN",
                 f'    TYPE "{self.id} STOP: teach setup {i} and run {self.name("cal")}"',
                 "    HALT", "  END"]
        if not self.n_ext:
            return L
        x, j = self.name("x"), self.name("j")
        watched = self.watched(st)
        if src or not self.reuses(st):
            if not watched:
                return L
            e = f"{src[0]}.e{src[1]}" if src else self.name(f"e{i}")
            cal = f"{src[0]}.cal" if src else self.name("cal")
            bad = self.name("bad")
            L += ["; waits until the track and positioners are where they were when the corners were touched",
                  f"  {bad} = 1", f"  WHILE {bad}==1 DO", f"    HERE #{j}", f"    DECOMPOSE {x}[1] = #{j}", f"    {bad} = 0"]
            for k in watched:
                jt = 7 + k
                L += [f"    IF ABS({x}[{jt}]-{e}[{jt}])>{short(self.ext_tol(k))} THEN",
                      f'      TYPE "{self.id}: JT{jt} is at ",{x}[{jt}],", the corners were touched at ",{e}[{jt}]',
                      f"      {bad} = 1", "    END"]
            L += [f"    IF {bad}==1 THEN",
                  f'      TYPE "{self.id}: move it there, then CONTINUE. Or stop, touch the corners again, run {cal}"',
                  "      PAUSE", "    END", "  END"]
        elif not self.holds(st):
            L += [f"  HERE #{j}", f"  DECOMPOSE {x}[1] = #{j}"]
            for k, v in enumerate(self.ext_values(st)):
                L += [f"  IF ABS({x}[{7 + k}]-{signed(v)})>{short(self.ext_tol(k))} THEN",
                      f'    TYPE "{self.id} STOP: JT{7 + k} is not at {short(v)}, run {self.id}"',
                      "    HALT", "  END"]
        return L

    def cal_lines(self, bodies):
        L = ["; run after teaching the corners: checks them against the drawing and sets the work frames",
             f"  CALL {self.name('init')}"]
        tol = short(self.proc["frame_tol"])
        for i, sp in bodies:
            if self.reuses(sp.setup):
                L.append(f"; setup {i} re-uses {sp.setup['frame']['var']}")
                continue
            f = sp.setup["frame"]
            o, x, y = (self.name(f"{c}{i}") for c in "oxy")
            P = {k: np.array(f[k], float) for k in "oxy"}
            sig, e = self.name(f"sig{i}"), self.name(f"e{i}")
            L += [f"; setup {i}: {ascii_text(sp.setup['name'], 40)}", f"  {sig} = 0"]
            conds = []
            for tail, a, b, la, lb, pa, pb in (("dox", o, x, "O", "X", "o", "x"), ("doy", o, y, "O", "Y", "o", "y"),
                                               ("dxy", x, y, "X", "Y", "x", "y")):
                var = self.name(tail)      # not a local: no program line may start with a period
                d = float(np.linalg.norm(P[pa] - P[pb]))
                L.append(f"  {var} = DISTANCE({a},{b})")
                L.append(f'  TYPE "{self.id} setup {i}  {la}-{lb} taught ",{var},"  drawing {d:.1f}"')
                conds.append(f"ABS({var}-{d:.2f})>{tol}")
            for c in conds:
                L += [f"  IF {c} THEN", f'    TYPE "{self.id} STOP: the taught corners do not match the drawing"',
                      "    HALT", "  END"]
            if self.n_ext:
                L.append("; where the track and positioners stood; they must not move between the corners")
            for k, v in enumerate(self.ext_values(sp.setup)):
                jt, t = 7 + k, short(self.ext_tol(k))
                L.append(f"  {e}[{jt}] = DEXT({o},{jt})")
                if k not in self.watched(sp.setup):
                    continue
                L += [f"  IF ABS(DEXT({x},{jt})-{e}[{jt}])+ABS(DEXT({y},{jt})-{e}[{jt}])>{t} THEN",
                      f'    TYPE "{self.id} STOP: JT{jt} moved while the corners of setup {i} were touched"',
                      "    HALT", "  END"]
                if not self.holds(sp.setup):
                    L += [f"  IF ABS({e}[{jt}]-{signed(v)})>{t} THEN",
                          f'    TYPE "{self.id} STOP: touch the corners of setup {i} with JT{jt} at {short(v)}"',
                          "    HALT", "  END"]
            L += [f"  POINT {self.frame_var(sp.setup, i)} = FRAME({o},{x},{y},{o})",
                  f"  {sig} = {frame_signature(sp.setup)}",
                  f'  TYPE "{self.id} setup {i} frame OK"']
        return L

    def run_lines(self, bodies):
        L = ["; the whole job: home, air moves and welds in order"]
        errs = [e for e in self.plan.issues if e.level == "error"]
        if errs:
            L += [f"; {len(errs)} PLANNING ERRORS WERE LEFT OPEN WHEN THIS FILE WAS WRITTEN"]
            L += [f";  {ascii_text(e.where + ': ' + e.text, 72)}" for e in errs[:8]]
            L += [f'  TYPE "{self.id}: {len(errs)} planning errors left open, see the program"', "  PAUSE"]
        if self.sensor:
            L += ["; sensor arm up (output off); nothing reports that it is up, so look"] + self.sensor_up()
        L += [f"  CALL {self.name('init')}"]
        home = self.cell.home
        n = 0
        for step, (i, sp) in enumerate(bodies):
            st = sp.setup
            L += [f"; ---- setup {i}: {ascii_text(st['name'], 40)}"]
            if self.holds(st):
                if step:
                    L += [f'  TYPE "{self.id}: prepare {ascii_text(st["name"], 30)}, then CONTINUE"', "  PAUSE"]
                L += [f"  HERE #{self.name('j')}", f"  DECOMPOSE {self.name('x')}[1] = #{self.name('j')}"]
            elif self.n_ext:
                # arm home first with the external axes where they are, then move the external axes
                x = self.name("x")
                cur = ",".join([short(q) for q in home] + [f"{x}[{7 + k}]" for k in range(self.n_ext)])
                L += [f"  HERE #{self.name('j')}", f"  DECOMPOSE {x}[1] = #{self.name('j')}"]
                L += self.joint_speed() + [f"  JMOVE #PPOINT({cur})"]
            L += self.joint_speed()
            L += [f"  JMOVE {self.ppoint(home, st)}", "  BREAK", f"  CALL {self.name(f'chk{i}')}"]
            vias = [v for k, v in sp.items if k == "via"]
            real = [v for v in vias if not v.home]
            vn = self.name(f"v{i}")
            for k, v in enumerate(real, 1):
                self.add_pose(f"{vn}[{k}]", T_inv(sp.F) @ v.T, st)
            if real and self.holds(st):
                L += self.hold_lines(vn, len(real))
            k = 0
            wrist = -1 if home[4] < 0 else 1
            for kind, it in sp.items:
                if kind == "weld":
                    n += 1
                    L.append(f"  CALL {self.name(f'w{n}')}")
                    wrist = it.wrist
                elif kind == "via":
                    if it.home:
                        L += self.joint_speed() + [f"  JMOVE {self.ppoint(home, st)}"]
                        wrist = -1 if home[4] < 0 else 1
                        continue
                    k += 1
                    if not it.auto:
                        L.append(f"; {ascii_text(it.name or 'waypoint', 50)}")
                        self.map.append({"kind": "via", "name": it.name, "pose": f"{vn}[{k}]"})
                    if it.motion == "L":
                        L += self.linear_speed(self.mot["air_mm_s"], self.mot["air_accuracy"])
                        L.append(f"  LMOVE {self.frame_var(st, i)}+{vn}[{k}]")
                    else:
                        if it.wrist and it.wrist != wrist:
                            L.append("  UWRIST" if it.wrist > 0 else "  DWRIST")
                        L += self.joint_speed()
                        L.append(f"  JMOVE {self.frame_var(st, i)}+{vn}[{k}]")
                    wrist = it.wrist or wrist
                elif kind == "pause":
                    L += ["  BREAK", f'  TYPE "{self.id}: {ascii_text(it.get("text") or "paused", 50)}"', "  PAUSE"]
                elif kind == "as":
                    L += ["  " + x for x in clean_lines(it.get("lines") or [])]
            L += self.joint_speed() + [f"  JMOVE {self.ppoint(home, st)}", "  BREAK"]
        L += [f'  TYPE "{self.id} finished"']
        return _drop_repeats(L)

    def joint_speed(self):
        return [f"  SPEED {short(self.mot['joint_pct'])} ALWAYS", f"  ACCURACY {short(self.mot['air_accuracy'])} ALWAYS"]

    def linear_speed(self, v, acc):
        return [f"  SPEED {short(v)} MM/S ALWAYS", f"  ACCURACY {short(acc)} ALWAYS"]

    def hold_lines(self, arr, n):
        # BREAK first: the controller plans one move ahead and must not see these poses change
        return ["; keep the track and positioners where they are",
                "  BREAK",
                f"  HERE {self.name('now')}",
                f"  FOR .i = 1 TO {n}",
                f"    POINT/EXT {arr}[.i] = {self.name('now')}",
                "  END"]

    # ---- one weld ------------------------------------------------------------
    def weld_program(self, n, i, sp: SetupPlan, w: WeldPlan):
        st, op = sp.setup, w.op
        Fi = T_inv(sp.F)
        arr = self.name(f"p{n}")
        wf = self.frame_var(st, i)
        sch = self.cell.schedule(op.get("schedule", 1))
        no = int(sch["no"])
        off = short(self.mot["proof_offset"])
        idx = 0
        passes = []
        for ps in w.passes:
            pts = []
            for kind, T in ps.keys:
                idx += 1
                self.add_pose(f"{arr}[{idx}]", Fi @ T, st)
                pts.append((kind, idx))
            passes.append(pts)
        pose = lambda k: f"{wf}+{arr}[{k}]"
        total = sum(ps.S[1] - ps.S[0] for ps in w.passes)
        L = [f"; {ascii_text(op['name'], 40)}: {w.seam.kind} {w.seam.angle:.0f} deg, {total:.1f} mm, schedule {no}"]
        if len(passes) > 1:
            L.append(f"; {len(passes)} stitches")
        L += [f"  CALL {self.name('init')}", f"  CALL {self.name(f'chk{i}')}"]
        if self.holds(st):
            L += self.hold_lines(arr, idx)
        L.append("  UWRIST" if w.wrist > 0 else "  DWRIST")
        L += self.joint_speed()
        L.append(f"  JAPPRO {pose(passes[0][0][1])},{short(self.mot['approach'])}")
        hop = min(2 * float(self.mot["near"]), float(self.mot["approach"]))
        for pi, pts in enumerate(passes):
            first = pts[0][1]
            L += self.linear_speed(self.mot["approach_mm_s"], 2)
            if pi:
                L.append(f"  LAPPRO {pose(first)},{short(hop)}")
            L.append(f"  LAPPRO {pose(first)},{short(self.mot['near'])}")
            L += [f"  IF {self.name('dry')}==1 THEN"]
            L += [f"    LAPPRO {pose(k)},{off}" for _, k in pts]
            L += ["  ELSE"] + ["  " + x for x in self.weld_lines(pts, pose, no, sch)] + ["  END"]
            L += self.linear_speed(self.mot["approach_mm_s"], 2)
            last = pi == len(passes) - 1
            L.append(f"  LDEPART {short(self.mot['retract'] if last else hop)}")
        self.program(self.name(f"w{n}"), _drop_repeats(L))
        self.map.append({"kind": "weld", "id": op["id"], "program": self.name(f"w{n}"), "poses": arr, "count": idx})

    def weld_lines(self, pts, pose, no, sch):
        kind = self.proc["kind"]
        crater = f",{no}" if self.proc.get("crater", True) and float(sch.get("crater_s", 0)) > 0 else ""
        L = []
        if kind == "arc":
            L.append(f"  LWS {pose(pts[0][1])}")
            for j, (k, idx) in enumerate(pts[1:], 1):
                last = j == len(pts) - 1
                if k == "mid":
                    L.append(f"  C1WC {pose(idx)},{no}")
                elif k == "arc":
                    L.append(f"  C2WE {pose(idx)},{no}{crater}" if last else f"  C2WC {pose(idx)},{no}")
                else:
                    L.append(f"  LWE {pose(idx)},{no}{crater}" if last else f"  LWC {pose(idx)},{no}")
            return L
        v = float(sch["speed"]) * 10 / 60
        L += [f"  LMOVE {pose(pts[0][1])}", "  BREAK"]
        wait, after = (float(self.proc.get(k) or 0) for k in ("signal_wait", "signal_after"))
        if self.sig:
            L += [f"  IF {self.name('dry')}==0 THEN", f"    SIGNAL {self.sig}"]
            L += [f"    TWAIT {short(wait)}"] * (wait > 0) + ["  END"]
        L += [f"  SPEED {short(v)} MM/S ALWAYS", "  ACCURACY 3 ALWAYS"]
        for k, idx in pts[1:]:
            L.append(f"  {'C1MOVE' if k == 'mid' else 'C2MOVE' if k == 'arc' else 'LMOVE'} {pose(idx)}")
        L.append("  BREAK")
        if self.sig:
            L += [f"  SIGNAL -{self.sig}"] + [f"  TWAIT {short(after)}"] * (after > 0)
        return L


def clean_lines(lines):
    """Operator's own AS lines: plain ASCII, no section keywords."""
    out = []
    for x in lines:
        x = str(x).encode("ascii", "ignore").decode().strip()
        if not x or x.startswith("."):
            continue
        out.append(x[:110])
    return out


def _drop_repeats(lines):
    """Remove SPEED/ACCURACY lines that repeat the value already in force."""
    out, state = [], {}
    for x in lines:
        s = x.strip()
        key = s.split(" ", 1)[0]
        if key in ("SPEED", "ACCURACY") and s.endswith("ALWAYS"):
            if state.get(key) == s:
                continue
            state[key] = s
        elif key in ("CALL", "IF", "ELSE", "END", "FOR", "PAUSE"):
            state = {}
        out.append(x)
    return out


def write(plan: Plan, now=None):
    """(AS text, map of welds to programs)"""
    w = Writer(plan, now)
    text = w.write()
    return text, w.map
