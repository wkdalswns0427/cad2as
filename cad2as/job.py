"""The job: what the operator decided.  Plain JSON so it can be saved, diffed and re-used."""

from __future__ import annotations

import copy
import re

import numpy as np

from .cad import CadError, Model
from .geom import T_from_xyzoat, T_inv, T_make, frame_from_points, unit, xyzoat_from_T
from .joints import _tri_hit

FORMAT = "cad2as-job"

# words that cannot be used as program or variable names
RESERVED = set("""abs above accel accuracy align and arc arcgas_off arcgas_on as asc atan2 base below bits break brake
call case ccenter clamp cos cp cshift dest decel decompose delay depart dext distance do draw drive dwrist dx dy dz else
end false fine for frame gotO halt help here hmove home hold if ignore insul_chk jappro jas jdepart jmove jws lappro las
ldepart lefty llimit lmove lock lwc lwe lws mod mvwait not null of off on one open close or pause pi point print prompt
pulse random reset return righty run rx ry rz scase sig signal sin speed sqrt stable step stop stp swait tdraw then tig
till time timer tool toolshape to trans tradd trsub true tshift twait twc twe type ulimit until uwrist value w1set w2set
wait weight while xmove xor""".lower().split())


def clean_id(s: str) -> str:
    """Make a valid short job id: a letter, then letters/digits, at most 6 characters."""
    s = re.sub(r"[^a-z0-9]", "", str(s or "").lower())
    s = re.sub(r"^[^a-z]+", "", s)[:6]
    if not s or s in RESERVED:
        s = "job1"
    return s


def new_job(model: Model | None = None) -> dict:
    job = {"format": FORMAT, "version": 1, "id": "job1", "title": "", "model": None, "roles": {},
           "setups": [], "counter": 0}
    if model is not None:
        stem = re.sub(r"\.[^.]*$", "", model.name)
        job["title"] = stem
        job["id"] = clean_id(stem)
        job["model"] = {"path": getattr(model, "source", model.path), "sha": model.sha, "name": model.name}
        job["setups"] = [new_setup(model, 1)]
    return job


def new_setup(model: Model, n: int) -> dict:
    o, x, y = suggest_reference(model)
    s = {"id": f"S{n}", "name": f"Setup {n}", "ext": {"mode": "hold", "values": [0, 0, 0]},
         "frame": {"o": o, "x": x, "y": y, "confirmed": False},
         "place": {"pose": [0, 0, 0, 0, 0, 0], "measured": False}, "ops": []}
    s["place"]["pose"] = default_place(model, "flat")
    o, x, y = suggest_reference(model, None, s["place"]["pose"])
    s["frame"].update(o=o, x=x, y=y)
    return s


def suggest_reference(model: Model, solids=None, pose=None):
    """Three corners that are easy to touch and far apart, all on one level of the part.

    With a part pose, the level faces the torch: up, or towards the robot when the part stands.
    """
    pts = np.array([p for e in model.edges if not e.hidden and (solids is None or e.solid in solids)
                    for p in (e.poly[0], e.poly[-1])])
    lo, hi = pts.min(0), pts.max(0)
    order = np.argsort(-(hi - lo))
    u, v, w = order[0], order[1], order[2]
    if u > v:
        u, v = v, u
    tris = model.triangles(solids)
    cen = (lo + hi) / 2
    up = np.zeros(3)
    up[w] = 1.0
    if pose is not None:
        facing = T_from_xyzoat(pose)[:3, :3] @ up @ np.array([0.0, -0.6, 1.0])
        if facing < 0:
            up = -up
    best = None
    levels = np.unique(np.round(pts[:, w], 2))
    for lev in levels[::-1] if up[w] > 0 else levels:
        top = pts[np.abs(pts[:, w] - lev) < 0.02]
        if len(top) < 3:
            continue
        uv = top[:, [u, v]]
        O = top[np.argmin(uv @ [1.0, 1.0])]
        X = top[np.argmax(uv @ [1.0, -1.0] - 1e-3 * np.abs(uv[:, 1] - O[v]))]
        Y = top[np.argmax(uv @ [-1.0, 1.0] - 1e-3 * np.abs(uv[:, 0] - O[u]))]
        area = np.linalg.norm(np.cross(X - O, Y - O))
        if area < 1e-3:
            continue
        # corners must be open towards the torch
        seen = 0
        for P in (O, X, Y):
            out = np.sign(P - cen) * 1.0
            out[w] = 0
            seen += not _tri_hit(tris, P + up + out, up, 400.0)
        score = area * (0.2 + 0.8 * seen / 3) * (1.0 if (lev - cen[w]) * up[w] > -1e-6 else 0.9)
        if best is None or score > best[0] * 1.001:
            best = (score, O, X, Y)
    if best is None:  # no flat level: take any three far-apart corners
        d = np.linalg.norm(pts - pts[0], axis=1)
        O = pts[np.argmax(d)]
        X = pts[np.argmax(np.linalg.norm(pts - O, axis=1))]
        Y = pts[np.argmax(np.linalg.norm(np.cross(pts - O, unit(X - O)), axis=1))]
        best = (0, O, X, Y)
    return [(np.round(p, 4) + 0.0).tolist() for p in best[1:]]


def reference_error(setup: dict, points, eps: float = 1.0) -> float:
    """How far (mm) a 1 mm teaching error at the reference corners can move the given points."""
    f = {k: np.array(setup["frame"][k], float) for k in "oxy"}
    F = frame_from_points(f["o"], f["x"], f["y"], f["o"])
    worst = 0.0
    P = np.atleast_2d(points)
    for k in "oxy":
        for d in np.eye(3):
            g = dict(f)
            g[k] = f[k] + eps * d
            G = frame_from_points(g["o"], g["x"], g["y"], g["o"])
            M = G @ T_inv(F)
            worst = max(worst, float(np.linalg.norm(P @ M[:3, :3].T + M[:3, 3] - P, axis=1).max()))
    return worst


def default_place(model: Model, style: str = "flat", dist: float = 1250.0, height: float = 150.0) -> list:
    """Part pose in base coordinates: part centred in front of the robot, flat or upright."""
    size = model.hi - model.lo
    order = np.argsort(-size)
    u, v, w = order[0], order[1], order[2]
    if u > v:
        u, v = v, u
    ex, ey, ez = np.eye(3)
    if style == "upright":       # largest face looks at the robot, long side along base X
        cols = {u: ex, v: ez}
    else:
        cols = {u: ex, v: ey}
    R = np.zeros((3, 3))
    for k, c in cols.items():
        R[:, k] = c
    a, b = (w + 1) % 3, (w + 2) % 3
    R[:, w] = np.cross(R[:, a], R[:, b])
    c = (model.lo + model.hi) / 2
    target = np.array([0, dist, height + (size[v] / 2 if style == "upright" else size[w] / 2)])
    return [round(x, 4) for x in xyzoat_from_T(T_make(R, target - R @ c))]


def frame_cad(setup: dict) -> np.ndarray:
    f = setup["frame"]
    try:
        return frame_from_points(f["o"], f["x"], f["y"], f["o"])
    except ValueError as e:
        raise CadError(f"{setup['name']}: {e}. Pick three corners that are not in one line.")


def place(setup: dict) -> np.ndarray:
    return T_from_xyzoat(setup["place"]["pose"])


def frame_base(setup: dict) -> np.ndarray:
    """Work frame in base coordinates as the controller would show it."""
    return place(setup) @ frame_cad(setup)


def set_frame_base(setup: dict, xyzoat) -> None:
    """Type in the work frame the controller measured."""
    setup["place"]["pose"] = [round(x, 5) for x in xyzoat_from_T(T_from_xyzoat(xyzoat) @ T_inv(frame_cad(setup)))]
    setup["place"]["measured"] = True


# ---- frames taught for another job ------------------------------------------

_FRAME_OF = re.compile(r"^([a-z][a-z0-9]{0,5})\.wf([1-9]\d?)$")


def reuses(setup: dict) -> bool:
    """True when the corners are not touched for this setup: its frame is already on the controller."""
    return setup["frame"].get("mode") == "reuse"


def frame_source(setup: dict):
    """(job id, setup number) whose corners were touched, when the frame is that of a cad2as job."""
    m = _FRAME_OF.match(str(setup["frame"].get("var") or ""))
    return (m.group(1), int(m.group(2))) if m and reuses(setup) else None


def frame_problem(job: dict, setup: dict):
    """What is wrong with the frame variable of a setup that re-uses one, or None."""
    if not reuses(setup):
        return None
    var = str(setup["frame"].get("var") or "")
    if not re.match(r"^[a-z][a-z0-9._]{0,14}$", var):
        return "Enter the frame that is already taught, for example f01.wf1 after touching the corners for job f01."
    own = f"{clean_id(job['id'])}.wf{job['setups'].index(setup) + 1}"
    if var == own:
        return f"{own} is the frame of this setup itself. Enter the frame of the job whose corners were touched."
    return None


def solids_by_role(job: dict, model: Model):
    """(part solids, obstacle solids) as sets of ids."""
    roles = job.get("roles") or {}
    part, obst = set(), set()
    for s in model.solids:
        r = roles.get(s.name, "part")
        if r == "part":
            part.add(s.id)
        if r in ("part", "fixture"):
            obst.add(s.id)
    return part, obst


def attach(job: dict, model: Model) -> list[str]:
    """Re-find every edge of a job in a (possibly re-exported) drawing.  Returns notes for the user."""
    notes = []
    changed = bool(job.get("model")) and job["model"].get("sha") and job["model"]["sha"] != model.sha
    if changed:
        notes.append("The drawing changed since this job was saved. Every weld was matched to its edge again; "
                     "check them before exporting.")
    for st in job["setups"]:
        for op in st["ops"]:
            if op["type"] != "weld":
                continue
            for r in op["refs"]:
                sig = r.get("sig")
                cur = model.edges[r["edge"]] if 0 <= r["edge"] < len(model.edges) else None
                if sig is None:
                    if cur is None:
                        raise CadError(f"{op['name']}: edge {r['edge']} does not exist in this drawing.")
                    r["sig"] = model.edge_signature(cur)
                    continue
                ok = cur is not None and abs(cur.length - sig["len"]) < 0.05 and \
                    np.linalg.norm(cur.at(cur.length / 2)[0] - np.array(sig["mid"])) < 0.05
                if not ok:
                    e = model.find_edge(sig)
                    if e is None:
                        op["lost"] = True
                        notes.append(f"{op['name'] or op['id']}: its edge no longer exists in the drawing. "
                                     "Delete this weld and pick it again.")
                        break
                    r["edge"] = e.id
            else:
                op.pop("lost", None)
    job["model"] = {"path": getattr(model, "source", model.path), "sha": model.sha, "name": model.name}
    return notes


def validate(job: dict) -> None:
    """Raise CadError for a job file that cannot be used."""
    if not isinstance(job, dict) or job.get("format") != FORMAT:
        raise CadError("This is not a cad2as job file.")
    if not isinstance(job.get("setups"), list):
        raise CadError("The job file has no setups.")
    job["id"] = clean_id(job.get("id"))
    ids = set()
    for st in job["setups"]:
        for key in ("frame", "place", "ops", "ext"):
            if key not in st:
                raise CadError(f"The job file is incomplete: setup {st.get('name', '?')} has no {key}.")
        for op in st["ops"]:
            if op.get("type") not in ("weld", "via", "pause", "as"):
                raise CadError(f"Unknown step type in the job: {op.get('type')}")
            if op["id"] in ids:
                raise CadError(f"Step id {op['id']} is used twice.")
            ids.add(op["id"])


def _next_name(job, kind, word):
    n = sum(1 for s in job["setups"] for o in s["ops"] if o["type"] == kind)
    used = {o["name"] for s in job["setups"] for o in s["ops"]}
    while True:
        n += 1
        if f"{word} {n}" not in used:
            return f"{word} {n}"


def weld_op(job: dict, model: Model, refs, out=None, schedule=1, name=None) -> dict:
    """A new weld step."""
    job["counter"] = job.get("counter", 0) + 1
    refs = copy.deepcopy(refs)
    for r in refs:
        r["sig"] = model.edge_signature(model.edges[r["edge"]])
    return {"type": "weld", "id": f"w{job['counter']}", "name": name or _next_name(job, "weld", "Weld"), "on": True,
            "refs": refs, "out": None if out is None else [float(x) for x in out], "reverse": False,
            "schedule": schedule, "trim": [0.0, 0.0], "stitch": None, "overlap": 5.0, "work": None, "travel": None,
            "roll": None, "wrist": None, "offset": [0.0, 0.0]}


def via_op(job: dict, pos, direction=None, motion="J", name=None) -> dict:
    job["counter"] = job.get("counter", 0) + 1
    return {"type": "via", "id": f"v{job['counter']}", "name": name or _next_name(job, "via", "Waypoint"), "on": True,
            "pos": [float(x) for x in pos], "dir": None if direction is None else [float(x) for x in direction],
            "motion": motion}
