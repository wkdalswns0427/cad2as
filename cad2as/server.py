"""Local web server: the app in the browser talks to this process on 127.0.0.1 only."""

from __future__ import annotations

import base64
import json
import mimetypes
import os
import re
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from . import __version__, as_writer, cad, inventor, joints as jointmod, verify
from . import job as jobmod
from .cad import CadError
from .cell import DEFAULTS, RANGES, Cell
from .geom import T_from_xyzoat, T_inv, T_make, rotx, roty, rotz, xyzoat_from_T
from .collide import Work
from .plan import Memo, SetupPlanner, make_plan, sample_pass
from .seam import Seam

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
STATIC = os.path.join(HERE, "static")
MAX_UPLOAD = 400 * 1024 * 1024


def b64(a, dtype) -> str:
    return base64.b64encode(np.ascontiguousarray(a, dtype=dtype).tobytes()).decode()


def _clean(o):
    """Make numpy values JSON safe."""
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return _clean(o.tolist())
    if isinstance(o, (np.floating, float)):
        f = float(o)
        return f if np.isfinite(f) else None
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


class Session:
    """The open drawing and the cell settings."""

    def __init__(self, root=ROOT):
        self.root = root
        self.cell_path = os.path.join(root, "cell.json")
        self.out = os.path.join(root, "out")
        self.work = os.path.join(root, "work")
        os.makedirs(self.out, exist_ok=True)
        os.makedirs(self.work, exist_ok=True)
        self.cell = Cell.load(self.cell_path)
        self.model = None
        self.joints = []
        self.memo = Memo()
        self.lock = threading.RLock()

    # ---- drawing -----------------------------------------------------------
    def open(self, path):
        path = os.path.expanduser(path.strip().strip('"'))
        self.model = cad.load(path)
        self.joints = []
        self.memo = Memo()
        return {"model": self.model_payload(), "job": jobmod.new_job(self.model)}

    def model_payload(self):
        m = self.model
        solids = []
        for s in m.solids:
            V, N, F, ranges = m.meshes[s.id]
            solids.append({"id": s.id, "name": s.name, "color": s.color, "surface": s.surface,
                           "size": (s.hi - s.lo).round(2).tolist(), "volume": round(s.volume, 1),
                           "pos": b64(V, "<f4"), "nor": b64(N, "<f4"), "idx": b64(F, "<u4")})
        es = [e for e in m.edges if not e.hidden]
        off = np.concatenate([[0], np.cumsum([len(e.poly) for e in es])]) if es else np.zeros(1)
        centres = []
        for e in es:
            if e.kind == "circle":
                centres.append(e.circle()[0].round(4).tolist())
        return {"name": m.name, "source": getattr(m, "source", m.path), "note": m.note, "sha": m.sha,
                "lo": m.lo, "hi": m.hi, "solids": solids,
                "edges": {"id": [e.id for e in es], "solid": [e.solid for e in es], "kind": [e.kind for e in es],
                          "len": [round(e.length, 3) for e in es], "off": off.astype(int),
                          "pts": b64(np.concatenate([e.poly for e in es]) if es else np.zeros((0, 3)), "<f4")},
                "centres": centres}

    def need_model(self):
        if self.model is None:
            raise CadError("Open a drawing first.")
        return self.model

    def find_joints(self, job, tol, min_len):
        m = self.need_model()
        part, _ = jobmod.solids_by_role(job, m)
        self.joints = jointmod.find(m, tol=float(tol), min_len=float(min_len), solids=part)
        return [self.joint_payload(j) for j in self.joints]

    def joint_payload(self, j):
        m = self.model
        return {"id": j.id, "kind": j.kind, "angle": j.angle, "length": j.length, "refs": j.refs, "out": j.bis,
                "poly": j.poly, "parts": [m.solids[s].name for s in j.solids], "reachable": j.reachable,
                "oneBody": j.one_body, "closed": j.closed}

    def new_weld(self, job, refs, out, schedule):
        m = self.need_model()
        part, _ = jobmod.solids_by_role(job, m)
        seam = Seam(m, refs, out=out, solids=part)      # raises with a clear message if it cannot be welded
        op = jobmod.weld_op(job, m, refs, out if out is not None else seam.out_mid, schedule)
        return {"op": op, "counter": job["counter"], "kind": seam.kind, "angle": seam.angle, "length": seam.length}

    def reach(self, job, sid, cands):
        """Which of these joints can be welded with the part where it is now?"""
        m = self.need_model()
        st = next(s for s in job["setups"] if s["id"] == sid)
        part, obst = jobmod.solids_by_role(job, m)
        work = self.memo.get(("work", id(m), m.sha, tuple(sorted(obst))), lambda: Work(m.triangles(obst)))
        sp = SetupPlanner(job, st, m, self.cell, work, part, [], self.memo)
        ok = []
        for c in cands:
            op = {"type": "weld", "id": "x", "name": "x", "refs": c["refs"], "out": c.get("out"), "schedule": c.get("schedule", 1),
                  "trim": [0, 0], "overlap": 5}
            try:
                w = sp.plan_weld(op, self.cell.home, None)
            except CadError:
                continue
            if w.ok and w.gap >= sp.clear and w.stats.get("position") != "overhead":
                ok.append(c["id"])
        return {"ok": ok}

    # ---- planning ------------------------------------------------------------
    def plan(self, job, want_run=True):
        m = self.need_model()
        jobmod.validate(job)
        notes = jobmod.attach(job, m)
        t0 = time.time()
        plan = make_plan(job, m, self.cell, self.memo)
        res = {"job": job, "notes": notes, "issues": [i.dict() for i in plan.issues], "ops": {}, "setups": [],
               "as": None, "verify": None, "run": None}
        for st in job["setups"]:
            entry = {"id": st["id"], "pose": jobmod.place(st)}
            try:
                F = jobmod.frame_cad(st)
                entry["frame"] = F
                entry["frameBase"] = xyzoat_from_T(jobmod.place(st) @ F)
            except CadError:
                entry["frame"] = entry["frameBase"] = None
            res["setups"].append(entry)
        for sp in plan.setups:
            for kind, it in sp.items:
                if kind == "weld":
                    res["ops"][it.op["id"]] = self.weld_payload(it)
        for st in job["setups"]:         # welds that could not be planned still get drawn
            for op in st["ops"]:
                if op["type"] == "weld" and op["id"] not in res["ops"]:
                    res["ops"][op["id"]] = self.unplanned_payload(job, op)
        try:
            text, where = as_writer.write(plan)
            res["as"], res["map"] = text, where
            if want_run:
                rep = verify.check(text, plan, m, self.cell)
                res["verify"] = {"lint": rep.lint, "errors": rep.errors, "pathError": rep.path_error,
                                 "angleError": rep.angle_error, "gap": rep.min_gap, "gapAt": rep.gap_at,
                                 "time": rep.time, "arcTime": rep.arc_time, "ok": rep.ok}
                res["run"] = self.run_payload(rep, plan)
        except CadError as e:
            res["asError"] = str(e)
        res["took"] = round(time.time() - t0, 2)
        return res

    def weld_payload(self, w):
        paths = [np.array([T[:3, 3] for T in sample_pass(p.keys)]) for p in w.passes]
        keys = [{"kind": k, "p": T[:3, 3], "w": T[:3, 2]} for p in w.passes for k, T in p.keys]
        return {"ok": w.ok, "kind": w.seam.kind, "angle": w.seam.angle, "length": w.seam.length, "closed": w.seam.closed,
                "paths": paths, "keys": keys, "roll": w.roll, "wrist": w.wrist, "gap": w.gap, "who": w.who,
                "stats": w.stats, "qMid": w.Q[len(w.Q) // 2] if w.Q is not None else None, "mid": {"p": w.seam.mid_frame.P, "out": w.seam.mid_frame.out, "t": w.seam.mid_frame.t}}

    def unplanned_payload(self, job, op):
        try:
            part, _ = jobmod.solids_by_role(job, self.model)
            s = Seam(self.model, op["refs"], out=op.get("out"), reverse=bool(op.get("reverse")), solids=part)
            return {"ok": False, "kind": s.kind, "angle": s.angle, "length": s.length, "closed": s.closed,
                    "paths": [s.polyline()], "keys": [], "stats": {},
                    "mid": {"p": s.mid_frame.P, "out": s.mid_frame.out, "t": s.mid_frame.t}}
        except Exception:
            return {"ok": False, "paths": [], "keys": [], "stats": {}}

    def run_payload(self, rep, plan):
        s = rep.samples
        if not s:
            return None
        jid = jobmod.clean_id(plan.job["id"])
        prog_op, n = {}, 0
        for sp in plan.setups:
            for k, w in sp.items:
                if k == "weld":
                    n += 1
                    prog_op[f"{jid}.w{n}"] = w.op["id"]
        first = next((i for i, sp in enumerate(plan.setups) if sp.items), 0)
        setups = [x.setup - 1 if x.setup else first for x in s]
        ops = [prog_op.get(x.prog, "") for x in s]
        ids = [sp.setup["id"] for sp in plan.setups]
        return {"t": b64([x.t for x in s], "<f4"), "q": b64([x.q for x in s], "<f4"),
                "tcp": b64([x.T[:3, 3] for x in s], "<f4"), "arc": [int(x.arc) for x in s], "op": ops,
                "setup": [ids[i] for i in setups], "prog": [x.prog for x in s], "line": [x.line for x in s], "n": len(s)}

    # ---- files ---------------------------------------------------------------------
    def export(self, job, force=False):
        res = self.plan(job)
        if res["as"] is None:
            raise CadError(res.get("asError") or "There is nothing to export yet.")
        bad = [i for i in res["issues"] if i["level"] == "error"]
        v = res["verify"]
        if not v["ok"] and v["lint"]:
            raise CadError("The program did not pass its own syntax check: " + "; ".join(v["lint"][:3]))
        if (bad or not v["ok"]) and not force:
            raise CadError(f"{len(bad) + len(v['errors'])} problems are still open.")
        jid = jobmod.clean_id(job["id"])
        p_as = os.path.join(self.out, f"{jid}.as")
        with open(p_as, "w", encoding="ascii", newline="") as f:
            f.write(res["as"])
        p_job = self.save_job(job)
        return {"as": res["as"], "path": p_as, "job": p_job, "name": f"{jid}.as"}

    def save_job(self, job):
        jobmod.validate(job)
        p = os.path.join(self.out, f"{jobmod.clean_id(job['id'])}.job.json")
        with open(p, "w", encoding="utf-8") as f:
            json.dump(_clean(job), f, indent=1, ensure_ascii=False)
        return p

    def open_job(self, job):
        jobmod.validate(job)
        src = (job.get("model") or {}).get("path", "")
        sha = (job.get("model") or {}).get("sha")
        if self.model is None or (sha and self.model.sha != sha):
            tries = [src, os.path.join(self.root, "samples", os.path.basename(src)),
                     os.path.join(self.work, os.path.basename(src))]
            p = next((t for t in tries if t and os.path.exists(t)), None)
            if p is None:
                raise CadError(f"The drawing of this job was not found ({os.path.basename(src)}). Open the drawing first, "
                               "then the job.")
            self.model = cad.load(p)
            self.joints = []
            self.memo = Memo()
        notes = jobmod.attach(job, self.model)
        return {"model": self.model_payload(), "job": job, "notes": notes}

    def jobs(self):
        out = []
        for n in sorted(os.listdir(self.out)):
            if n.endswith(".job.json"):
                out.append({"name": n, "time": os.path.getmtime(os.path.join(self.out, n))})
        return out

    def samples(self):
        d = os.path.join(self.root, "samples")
        return sorted(n for n in os.listdir(d) if n.lower().endswith((".step", ".stp"))) if os.path.isdir(d) else []

    # ---- settings ---------------------------------------------------------------------
    def set_cell(self, data):
        c = Cell(data)
        probs = c.problems()
        if probs:
            raise CadError(" ".join(probs))
        self.cell = c
        c.save(self.cell_path)
        return c.data

    def where_test(self, jt, xyzoat, tool):
        """Compare a WHERE readout with the robot model and say what fits."""
        q = np.array(jt, float)
        T = T_from_xyzoat(xyzoat)
        Tt = T_from_xyzoat(tool) if tool else np.eye(4)
        out = []
        for z0, label in ((0.0, "mounting surface"), (430.0, "JT2 height")):
            arm = Cell(dict(self.cell.data, robot=dict(self.cell["robot"], base_z0=z0))).arm
            M = arm.fk(q) @ Tt
            d = M[:3, 3] - T[:3, 3]
            ang = float(np.degrees(np.arccos(np.clip((np.trace(M[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))))
            out.append({"base": label, "base_z0": z0, "mm": float(np.linalg.norm(d)), "xyz": d, "deg": ang,
                        "model": xyzoat_from_T(M)})
        best = min(out, key=lambda r: r["mm"])
        ok = best["mm"] < 5.0 and best["deg"] < 1.0
        return {"results": out, "best": best, "ok": ok}

    def move_part(self, job, sid, action):
        """Preset or nudge of the part position of one setup."""
        m = self.need_model()
        st = next(s for s in job["setups"] if s["id"] == sid)
        kind = action["kind"]
        if kind in ("flat", "upright"):
            st["place"]["pose"] = jobmod.default_place(m, kind, float(action.get("dist", 1250)),
                                                       float(action.get("height", 150)))
            st["place"]["measured"] = False
        elif kind == "frame":
            jobmod.set_frame_base(st, [float(x) for x in action["xyzoat"]])
        elif kind == "turn":
            T = jobmod.place(st)
            c = T[:3, :3] @ ((m.lo + m.hi) / 2) + T[:3, 3]
            R = {"x": rotx, "y": roty, "z": rotz}[action["axis"]](float(action["deg"]))
            st["place"]["pose"] = [round(x, 4) for x in xyzoat_from_T(T_make(R, c - R @ c) @ T)]
            st["place"]["measured"] = False
        elif kind == "shift":
            T = jobmod.place(st)
            T[:3, 3] += np.array([float(x) for x in action["d"]])
            st["place"]["pose"] = [round(x, 4) for x in xyzoat_from_T(T)]
            st["place"]["measured"] = False
        elif kind != "suggest":
            raise CadError(f"unknown action {kind}")
        if kind == "suggest" or (kind in ("flat", "upright", "turn") and not st["frame"].get("confirmed")
                                 and st["frame"].get("picked") is not True):
            # corners nobody has chosen yet follow the side that faces the torch
            part, _ = jobmod.solids_by_role(job, m)
            o, x, y = jobmod.suggest_reference(m, part, st["place"]["pose"])
            st["frame"].update(o=o, x=x, y=y, confirmed=False, picked=False)
        return {"job": job}

    def new_setup(self, job, copy_from=None):
        import copy as _copy
        m = self.need_model()
        n = len(job["setups"]) + 1
        while any(s["id"] == f"S{n}" for s in job["setups"]):
            n += 1
        st = jobmod.new_setup(m, n)
        src = next((s for s in job["setups"] if s["id"] == copy_from), None)
        if src:
            st["frame"] = _copy.deepcopy(src["frame"])
            st["frame"].update(confirmed=False, picked=False)
            st["place"] = _copy.deepcopy(src["place"])
            st["place"]["measured"] = False
            st["ext"] = _copy.deepcopy(src["ext"])
        job["setups"].append(st)
        return {"job": job, "id": st["id"]}

    def auto_order(self, job, sid):
        """Shortest-first order of the welds between waypoints and pauses: nearest end, similar torch direction."""
        m = self.need_model()
        part, _ = jobmod.solids_by_role(job, m)
        st = next(s for s in job["setups"] if s["id"] == sid)
        out, group = [], []

        def flush():
            if len(group) < 2:
                out.extend(group)
                group.clear()
                return
            info = []
            for o in group:
                try:
                    s = Seam(m, o["refs"], out=o.get("out"), reverse=bool(o.get("reverse")), solids=part)
                    info.append((o, s.frame(0).P, s.frame(s.length).P, s.out_mid))
                except CadError:
                    info.append((o, np.zeros(3), np.zeros(3), np.array([0, 0, 1.0])))
            rest = list(info)
            up = T_inv(jobmod.place(st))[:3, :3] @ np.array([0, 0, 1.0])
            cur = min(rest, key=lambda x: (round(-float(x[3] @ up), 1), float(np.linalg.norm(x[1]))))
            rest.remove(cur)
            seq = [cur]
            while rest:
                nxt = min(rest, key=lambda x: np.linalg.norm(x[1] - cur[2])
                          + 4.0 * np.degrees(np.arccos(np.clip(x[3] @ cur[3], -1, 1))))
                rest.remove(nxt)
                seq.append(nxt)
                cur = nxt
            out.extend(x[0] for x in seq)
            group.clear()

        for o in st["ops"]:
            if o["type"] == "weld":
                group.append(o)
            else:
                flush()
                out.append(o)
        flush()
        st["ops"] = out
        return {"job": job}


class Handler(BaseHTTPRequestHandler):
    session: Session = None
    protocol_version = "HTTP/1.1"

    # ---- plumbing -----------------------------------------------------------------
    def log_message(self, fmt, *args):
        pass

    def _local(self) -> bool:
        """Only pages served by this process may call it."""
        host = (self.headers.get("Host") or "").rsplit(":", 1)[0].strip("[]").lower()
        if host not in ("127.0.0.1", "localhost", "::1"):
            return False
        origin = self.headers.get("Origin")
        return origin is None or urlparse(origin).hostname in ("127.0.0.1", "localhost", "::1")

    def send(self, code, body: bytes, ctype, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, obj, code=200):
        self.send(code, json.dumps(_clean(obj)).encode(), "application/json")

    def do_GET(self):
        if not self._local():
            return self.json({"error": "local use only"}, 403)
        u = urlparse(self.path)
        if u.path.startswith("/api/"):
            return self.route(u.path[5:], parse_qs(u.query), None)
        rel = "index.html" if u.path == "/" else u.path.lstrip("/")
        full = os.path.realpath(os.path.join(STATIC, rel))
        if not full.startswith(os.path.realpath(STATIC) + os.sep) or not os.path.isfile(full):
            return self.send(404, b"not found", "text/plain")
        ctype = {".js": "text/javascript", ".css": "text/css", ".html": "text/html; charset=utf-8"}.get(
            os.path.splitext(full)[1]) or mimetypes.guess_type(full)[0] or "application/octet-stream"
        with open(full, "rb") as f:
            self.send(200, f.read(), ctype)

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not self._local() or n > MAX_UPLOAD:
            self.close_connection = True
            return self.json({"error": "refused"}, 403 if n <= MAX_UPLOAD else 413)
        u = urlparse(self.path)
        body = self.rfile.read(n)
        if not u.path.startswith("/api/"):
            return self.json({"error": "unknown"}, 404)
        return self.route(u.path[5:], parse_qs(u.query), body)

    def route(self, name, query, body):
        s = self.session
        try:
            with s.lock:
                if name == "upload":
                    fn = re.sub(r"[^\w.\- ]", "_", os.path.basename((query.get("name") or ["drawing.step"])[0]))[-120:]
                    ext = os.path.splitext(fn)[1].lower()
                    if ext not in cad.CAD_TYPES + cad.INVENTOR_TYPES:
                        raise CadError(f"{ext or 'This file type'} is not supported. Open a STEP file, or an Inventor .ipt/.iam.")
                    p = os.path.join(s.work, fn)
                    with open(p, "wb") as f:
                        f.write(body)
                    return self.json(s.open(p))
                data = json.loads(body) if body else {}
                fn = getattr(self, "api_" + re.sub(r"\W", "_", name), None)
                if fn is None:
                    return self.json({"error": f"unknown call {name}"}, 404)
                return self.json(fn(s, data))
        except CadError as e:
            return self.json({"error": str(e)}, 400)
        except (KeyError, StopIteration, ValueError, TypeError) as e:
            traceback.print_exc()
            return self.json({"error": f"The request could not be handled ({type(e).__name__}: {e})."}, 400)
        except Exception as e:  # noqa: BLE001 - report anything else to the page
            traceback.print_exc()
            return self.json({"error": f"Internal error: {type(e).__name__}: {e}"}, 500)

    # ---- calls -----------------------------------------------------------------------
    def api_state(self, s, d):
        return {"version": __version__, "cell": s.cell.data, "defaults": DEFAULTS, "ranges": RANGES,
                "model": s.model_payload() if s.model else None, "samples": s.samples(), "jobs": s.jobs(),
                "inventor": inventor.status(), "out": s.out}

    def api_open(self, s, d):
        return s.open(d["path"])

    def api_sample(self, s, d):
        if d["name"] not in s.samples():
            raise CadError("unknown sample")
        return s.open(os.path.join(s.root, "samples", d["name"]))

    def api_joints(self, s, d):
        return {"joints": s.find_joints(d["job"], d.get("tol", 0.5), d.get("minLen", 8))}

    def api_reach(self, s, d):
        return s.reach(d["job"], d["setup"], d["joints"])

    def api_weld(self, s, d):
        return s.new_weld(d["job"], d["refs"], d.get("out"), d.get("schedule", 1))

    def api_via(self, s, d):
        op = jobmod.via_op(d["job"], d["pos"], d.get("dir"), d.get("motion", "J"))
        return {"op": op, "counter": d["job"]["counter"]}

    def api_plan(self, s, d):
        return s.plan(d["job"])

    def api_export(self, s, d):
        return s.export(d["job"], bool(d.get("force")))

    def api_job_save(self, s, d):
        return {"path": s.save_job(d["job"])}

    def api_job_open(self, s, d):
        if "name" in d:
            n = os.path.basename(d["name"])
            with open(os.path.join(s.out, n), encoding="utf-8") as f:
                return s.open_job(json.load(f))
        return s.open_job(d["job"])

    def api_cell(self, s, d):
        return {"cell": s.set_cell(d["cell"])}

    def api_where(self, s, d):
        return s.where_test(d["jt"], d["xyzoat"], d.get("tool"))

    def api_place(self, s, d):
        return s.move_part(d["job"], d["setup"], d["action"])

    def api_setup_new(self, s, d):
        return s.new_setup(d["job"], d.get("copy"))

    def api_order(self, s, d):
        return s.auto_order(d["job"], d["setup"])


def serve(port=8765, root=ROOT, open_browser=True, ready=None):
    Handler.session = Session(root)
    for p in range(port, port + 20):
        try:
            httpd = ThreadingHTTPServer(("127.0.0.1", p), Handler)
            break
        except OSError:
            continue
    else:
        raise SystemExit("No free port found.")
    url = f"http://127.0.0.1:{httpd.server_port}/"
    print(f"cad2as {__version__} is running at {url}")
    print("Keep this window open. Press Ctrl+C to stop.")
    if open_browser:
        import webbrowser
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    if ready:
        ready(httpd)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
