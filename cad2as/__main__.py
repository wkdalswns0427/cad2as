"""Command line.

    python -m cad2as                         start the app
    python -m cad2as joints part.step        list the joints found in a drawing
    python -m cad2as generate job.json       plan a saved job and write the .as file
    python -m cad2as check file.as           syntax check of an AS file
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys

from . import __version__


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="cad2as", description="CAD drawing to Kawasaki AS weld program")
    ap.add_argument("--version", action="version", version=__version__)
    sub = ap.add_subparsers(dest="cmd")
    p = sub.add_parser("serve", help="start the app (default)")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--root", default=None, help="folder for cell.json, out and work")
    p = sub.add_parser("joints", help="list the joints found in a drawing")
    p.add_argument("drawing")
    p.add_argument("--tol", type=float, default=0.5)
    p.add_argument("--min-length", type=float, default=8.0)
    p = sub.add_parser("generate", help="plan a saved job and write the .as file")
    p.add_argument("job")
    p.add_argument("--drawing", help="use this drawing instead of the one named in the job")
    p.add_argument("--cell", help="cell.json to use")
    p.add_argument("-o", "--output")
    p.add_argument("--force", action="store_true", help="write the file even when problems are open")
    p = sub.add_parser("check", help="syntax check of an AS file")
    p.add_argument("file")
    p.add_argument("--axes", type=int, default=None, help="number of robot axes (pose rows must match)")
    a = ap.parse_args(argv)

    if a.cmd in (None, "serve"):
        from .server import ROOT, serve
        serve(getattr(a, "port", 8765), getattr(a, "root", None) or ROOT, not getattr(a, "no_browser", False))
        return 0
    from .cad import CadError
    try:
        return {"joints": cmd_joints, "generate": cmd_generate, "check": cmd_check}[a.cmd](a)
    except CadError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1


def cmd_joints(a) -> int:
    from . import cad, joints
    m = cad.load(a.drawing)
    js = joints.find(m, a.tol, a.min_length)
    for j in js:
        if j.reachable:
            names = " + ".join(m.solids[s].name for s in j.solids)
            print(f"{j.id:4d}  {j.kind:15s} {j.angle:5.0f} deg {j.length:9.1f} mm  {names}")
    n = sum(1 for j in js if not j.reachable)
    print(f"{len(js) - n} joints, {n} more inside tubes or covered")
    return 0


def cmd_generate(a) -> int:
    from . import as_writer, cad, verify
    from . import job as jobmod
    from .cell import Cell
    from .plan import make_plan
    from .server import ROOT
    with open(a.job, encoding="utf-8") as f:
        job = json.load(f)
    jobmod.validate(job)
    src = a.drawing or (job.get("model") or {}).get("path", "")
    if not os.path.exists(src):
        alt = os.path.join(os.path.dirname(os.path.abspath(a.job)), os.path.basename(src))
        src = alt if os.path.exists(alt) else src
    m = cad.load(src)
    for n in jobmod.attach(job, m):
        print("Note:", n)
    cell = Cell.load(a.cell or os.path.join(ROOT, "cell.json"))
    plan = make_plan(job, m, cell)
    for i in plan.issues:
        print(f"{i.level:5s} {i.where:5s} {i.text}")
    text, _ = as_writer.write(plan)
    rep = verify.check(text, plan, m, cell)
    for x in rep.lint + rep.errors:
        print("check", x)
    print(f"weld path within {rep.path_error:.3f} mm of the drawing, smallest clearance {rep.min_gap:.1f} mm, "
          f"about {rep.time:.0f} s ({rep.arc_time:.0f} s arc)")
    if (plan.errors or not rep.ok) and not a.force:
        print("Not written: fix the errors above, or use --force.", file=sys.stderr)
        return 2
    out = a.output or os.path.splitext(a.job)[0].replace(".job", "") + ".as"
    with open(out, "w", encoding="ascii", newline="") as f:
        f.write(text)
    print("wrote", out)
    return 0


def cmd_check(a) -> int:
    from . import as_lang
    with open(a.file, encoding="ascii", errors="replace", newline="") as f:
        text = f.read()
    probs = as_lang.lint(text, None if a.axes is None else a.axes - 6)
    # reference corners are taught with HERE, so the file never defines them
    taught = sorted({m.group(1) for x in probs for m in [re.search(r" (\S+\.[oxy]\d) is never defined$", x)] if m})
    probs = [x for x in probs if not re.search(r" \S+\.[oxy]\d is never defined$", x)]
    if taught:
        print("to be taught on the robot:", ", ".join(taught))
    for x in probs:
        print(x)
    print("no problems found" if not probs else f"{len(probs)} problems")
    return 1 if probs else 0


if __name__ == "__main__":
    sys.exit(main())
