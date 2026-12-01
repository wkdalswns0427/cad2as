"""Random jobs: whenever the planner reports no errors, the executed AS file must be clean too.

    python tests/fuzz.py [cases] [seed]
"""
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from cad2as import as_writer, job as J, joints, verify            # noqa: E402
from cad2as.cell import Cell                                       # noqa: E402
from cad2as.geom import T_make, rot_axis, xyzoat_from_T            # noqa: E402
from cad2as.plan import make_plan                                  # noqa: E402
from shapes import model, samples                                  # noqa: E402


def random_job(m, js, rng, cell):
    job = J.new_job(m)
    job["id"] = "fz"
    n_setups = 1 if rng.random() < 0.7 else 2
    for s in range(n_setups):
        if s:
            job["setups"].append(J.new_setup(m, s + 1))
        st = job["setups"][s]
        st["place"]["pose"] = J.default_place(m, "flat" if rng.random() < 0.6 else "upright",
                                              rng.uniform(800, 1500), rng.uniform(-200, 500))
        T = J.place(st)
        c = T[:3, :3] @ ((m.lo + m.hi) / 2) + T[:3, 3]
        R = rot_axis(rng.normal(size=3), rng.uniform(0, 50)) if rng.random() < 0.7 else np.eye(3)
        T = T_make(R, c - R @ c + np.array([rng.uniform(-500, 500), 0, 0])) @ T
        st["place"]["pose"] = xyzoat_from_T(T)
        if cell.n_ext and rng.random() < 0.3:
            st["ext"] = {"mode": "set", "values": list(rng.uniform(-100, 1000, 3).round(1))}
        if rng.random() < 0.2:
            st["ext"]["ignore"] = [int(rng.integers(7, 10))]
        if rng.random() < 0.2:
            st["frame"].update(mode="reuse", var=str(rng.choice(["other.wf1", "other.wf2", "fix.frame"])))
        for k in rng.permutation(len(js))[: rng.integers(1, 6)]:
            j = js[k]
            op = J.weld_op(job, m, j.refs, j.bis, schedule=int(rng.integers(1, 4)))
            op["reverse"] = bool(rng.random() < 0.5)
            if j.length > 60 and rng.random() < 0.3:
                op["stitch"] = {"len": 20, "gap": 25}
            if j.length > 30 and rng.random() < 0.3:
                op["trim"] = [float(rng.uniform(0, 8)), float(rng.uniform(0, 8))]
            if rng.random() < 0.15:
                op["wrist"] = int(rng.choice([-1, 1]))
            if rng.random() < 0.2:
                op["travel"] = float(rng.uniform(-15, 20))
            st["ops"].append(op)
            if rng.random() < 0.25:
                p = np.mean(j.poly, axis=0) + 220 * j.bis + rng.normal(size=3) * 30
                st["ops"].append(J.via_op(job, p, None, "L" if rng.random() < 0.2 else "J"))
    return job


def main(cases=150, seed=1):
    rng = np.random.default_rng(seed)
    parts = []
    for fn in (samples.window_frame, samples.window_frame, samples.t_joint, samples.tube_on_plate, samples.lap_joint,
               samples.saddle):
        m = model(fn())
        parts.append((fn.__name__, m, [j for j in joints.find(m) if j.reachable and not j.one_body]))
    stats = {"clean": 0, "with errors": 0, "nothing": 0}
    bad = []
    t0 = time.time()
    for k in range(cases):
        name, m, js = parts[rng.integers(len(parts))]
        cell = Cell({"robot": {"axes": int(rng.choice([6, 7, 9]))}, "process": {"circular": bool(rng.random() < 0.8),
                                                                                         "kind": "signal" if rng.random() < 0.15 else "arc"},
                     "torch": {"sensor": {"on": bool(rng.random() < 0.3)}}})
        job = random_job(m, js, rng, cell)
        plan = make_plan(job, m, cell)
        try:
            text, _ = as_writer.write(plan)
        except J.CadError:
            stats["nothing"] += 1
            continue
        rep = verify.check(text, plan, m, cell)
        if plan.errors:
            stats["with errors"] += 1
            if rep.lint:
                bad.append((k, name, rep.lint[:2]))
            continue
        stats["clean"] += 1
        if not rep.ok or rep.path_error > 0.35 or rep.angle_error > 1.0 or rep.min_gap < -0.2:
            bad.append((k, name, rep.lint[:2], rep.errors[:2], round(rep.path_error, 3), round(rep.angle_error, 2),
                        round(rep.min_gap, 1), rep.gap_at))
    print(f"{cases} jobs in {time.time() - t0:.0f} s: {stats}")
    for b in bad:
        print("  MISMATCH", b)
    return len(bad)


if __name__ == "__main__":
    sys.exit(1 if main(*(int(x) for x in sys.argv[1:3])) else 0)
