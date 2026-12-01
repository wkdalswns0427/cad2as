"""Check a written AS file by running it, independent of the planner."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import as_lang
from . import job as jobmod
from .cad import Model
from .cell import Cell
from .collide import Torch, Work, against
from .geom import T_make
from .plan import Plan, sample_pass


@dataclass
class Report:
    lint: list = field(default_factory=list)
    errors: list = field(default_factory=list)
    notes: list = field(default_factory=list)
    path_error: float = 0.0       # worst distance between the AS weld path and the drawing, mm
    angle_error: float = 0.0      # worst torch direction error, deg
    min_gap: float = np.inf       # smallest torch/arm clearance over the whole run, mm
    gap_at: tuple = ("", 0, "")
    time: float = 0.0
    arc_time: float = 0.0
    samples: list = field(default_factory=list)

    @property
    def ok(self):
        return not self.lint and not self.errors


def taught_names(job) -> set:
    j = jobmod.clean_id(job["id"])
    out = set()
    for i, s in enumerate(job["setups"], 1):
        out |= {f"{j}.{c}{i}" for c in "oxy"}
        if jobmod.reuses(s):
            out.add(str(s["frame"].get("var") or "").lower())
            src = jobmod.frame_source(s)
            if src:
                out |= {f"{src[0]}.e{src[1]}", f"{src[0]}.sig{src[1]}"}
    return out


def make_vm(text: str, job: dict, cell: Cell, ext=None, tool=None, place=None) -> as_lang.VM:
    """Interpreter with the reference corners "taught" where the plan says the part is."""
    f = as_lang.parse(text)
    vm = as_lang.VM(f, cell.arm, cell.T_tool if tool is None else tool, cell.n_ext, cell.home,
                    ext or [1000.0 + 100 * k for k in range(cell.n_ext)],
                    cell["process"]["signal_on"] if cell["process"]["kind"] == "signal" else 0)
    j = jobmod.clean_id(job["id"])
    at = list(vm.ext)              # where the track and positioners stand while the corners are touched
    for i, s in enumerate(job["setups"], 1):
        T = jobmod.place(s) if place is None else place
        if (s.get("ext") or {}).get("mode") == "set":
            v = [float(x or 0) for x in (s["ext"].get("values") or [])][: cell.n_ext]
            at = v + [0.0] * (cell.n_ext - len(v))
        if not jobmod.reuses(s):
            for c in "oxy":
                p = T @ np.array(list(s["frame"][c]) + [1.0])
                vm.trans[f"{j}.{c}{i}"] = (T_make(np.eye(3), p[:3]), list(at))
            continue
        vm.trans[str(s["frame"].get("var") or "").lower()] = (T @ jobmod.frame_cad(s), [0.0] * cell.n_ext)
        src = jobmod.frame_source(s)
        if src:
            vm.reals[f"{src[0]}.sig{src[1]}"] = 1.0
            for k, v in enumerate(at):
                vm.reals[f"{src[0]}.e{src[1]}[{7 + k}]"] = v
    return vm


def check(text: str, plan: Plan, model: Model, cell: Cell) -> Report:
    """Lint the file, run it, and compare what the arm does with the drawing."""
    job = plan.job
    rep = Report()
    rep.lint = as_lang.lint(text, cell.n_ext, taught_names(job))
    if rep.lint:
        return rep
    j = jobmod.clean_id(job["id"])
    vm = make_vm(text, job, cell)
    start_ext = list(vm.ext)
    try:
        end = vm.run(f"{j}.cal")
        if end != "finished":
            rep.errors.append(f"frame check stopped: {end}; {vm.output[-1] if vm.output else ''}")
            return rep
        vm.output.clear()
        end = vm.run(j)
        if end != "finished":
            rep.errors.append(f"program stopped: {end}; {vm.output[-1] if vm.output else ''}")
    except as_lang.ASError as e:
        rep.errors.append(str(e))
    rep.samples, rep.time = vm.samples, vm.t
    all_hold = all((s.get("ext") or {}).get("mode", "hold") != "set" for s in job["setups"])
    if all_hold and vm.ext != start_ext or all_hold and vm.ext_log:
        rep.errors.append("an external axis moves although it should be held")
    _compare(rep, vm, plan, cell)
    _clearance(rep, vm, plan, model, cell)
    if rep.min_gap < -0.2 and not rep.errors:
        prog, line, who = rep.gap_at
        a, what = against(who)
        rep.errors.append(f"{a} overlaps {what} by {-rep.min_gap:.0f} mm in {prog} line {line}")
    return rep


def _compare(rep, vm, plan, cell):
    """Every weld of the plan must appear in the run, on the seam and with the right torch direction."""
    want = []
    n = 0
    for sp in plan.setups:
        for k, w in sp.items:
            if k == "weld":
                n += 1
                for ps in w.passes:
                    want.append((n, sp, w, ps))
    runs, cur = [], None
    for s in vm.samples:
        if s.arc:
            if cur is None:
                cur = []
            cur.append(s)
        elif cur is not None:
            runs.append(cur)
            cur = None
    if cur:
        runs.append(cur)
    if plan.cell["process"]["kind"] == "path":
        return              # nothing in the file marks where a weld starts
    if len(runs) != len(want) and not rep.errors:
        rep.errors.append(f"{len(runs)} welds are run but {len(want)} were planned")
        return
    for (n, sp, w, ps), run in zip(want, runs):
        A = np.array([s.T for s in run])
        # dense reference from the plan, in base coordinates
        ref = np.einsum("ij,njk->nik", sp.T_bp, np.array(sample_pass(ps.keys)))
        a, d = ref[:-1, :3, 3], np.diff(ref[:, :3, 3], axis=0)
        l2 = np.maximum(np.einsum("ij,ij->i", d, d), 1e-12)
        for T in A:
            P = T[:3, 3]
            t = np.clip(np.einsum("ij,ij->i", P - a, d) / l2, 0, 1)
            q = a + d * t[:, None]
            dist = np.linalg.norm(q - P, axis=1)
            # overlapping passes (a closed seam) come by twice: take the best match among the nearest
            ok = np.nonzero(dist < dist.min() + 0.02)[0]
            w = ref[ok][:, :3, 2] * (1 - t[ok])[:, None] + ref[ok + 1][:, :3, 2] * t[ok][:, None]
            w /= np.linalg.norm(w, axis=1, keepdims=True)
            ang = np.degrees(np.arccos(np.clip(w @ T[:3, 2], -1, 1))).min()
            rep.path_error = max(rep.path_error, float(dist.min()))
            rep.angle_error = max(rep.angle_error, float(ang))
        rep.arc_time += run[-1].t - run[0].t
    if rep.path_error > 0.35:
        rep.errors.append(f"the AS path leaves a seam by {rep.path_error:.2f} mm")
    if rep.angle_error > 5.0:
        rep.errors.append(f"the torch direction in the AS file is off by {rep.angle_error:.1f} degrees")


def _clearance(rep, vm, plan, model, cell):
    if not vm.samples:
        return
    part, obst = jobmod.solids_by_role(plan.job, model)
    work = Work(model.triangles(obst))
    torch = Torch(cell)
    # every setup starts by calling its own check program
    first = next((i for i, sp in enumerate(plan.setups) if sp.items), 0)
    idx = np.array([s.setup - 1 if s.setup else first for s in vm.samples])
    Q = np.array([s.q for s in vm.samples])
    for i, sp in enumerate(plan.setups):
        m = np.nonzero(idx == i)[0]
        if not len(m):
            continue
        links = cell.arm.fk_links_batch(Q[m])
        gap, who = torch.check(work, sp.T_bp, links[-1], links)
        k = int(gap.argmin())
        if gap[k] < rep.min_gap:
            s = vm.samples[m[k]]
            rep.min_gap, rep.gap_at = float(gap[k]), (s.prog, s.line, who[k])
