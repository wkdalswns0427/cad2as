"""The calls the page makes, over real HTTP."""
import json
import os
import threading
import urllib.error
import urllib.request

import pytest

from cad2as import server
from cad2as.geom import xyzoat_from_T
from cad2as.robot import Arm
from cad2as.cell import Cell
from shapes import samples


@pytest.fixture(scope="module")
def app(tmp_path_factory):
    root = tmp_path_factory.mktemp("app")
    (root / "samples").mkdir()
    samples.write_step(str(root / "samples" / "tee.step"), samples.t_joint())
    box = {}
    ev = threading.Event()

    def ready(httpd):
        box["httpd"] = httpd
        ev.set()

    threading.Thread(target=server.serve, kwargs=dict(port=8931, root=str(root), open_browser=False, ready=ready),
                     daemon=True).start()
    assert ev.wait(10)
    base = f"http://127.0.0.1:{box['httpd'].server_port}"

    def call(name, body=None, raw=None, headers=None):
        data = raw if raw is not None else None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(base + "/api/" + name, data=data, headers=headers or {})
        try:
            with urllib.request.urlopen(req) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    call.base, call.root = base, root
    yield call
    box["httpd"].shutdown()


def test_whole_round(app):
    code, st = app("state")
    assert code == 200 and st["samples"] == ["tee.step"] and st["model"] is None
    code, r = app("plan", {"job": {}})
    assert code == 400 and "Open a drawing" in r["error"]
    code, r = app("sample", {"name": "tee.step"})
    assert code == 200
    job = r["job"]
    assert len(r["model"]["solids"]) == 2 and r["model"]["edges"]["id"]
    code, r = app("joints", {"job": job, "tol": 0.5, "minLen": 8})
    js = [j for j in r["joints"] if j["length"] > 200]
    assert len(js) == 2
    code, r = app("reach", {"job": job, "setup": "S1", "joints": [dict(id=j["id"], refs=j["refs"], out=j["out"]) for j in js]})
    assert sorted(r["ok"]) == sorted(j["id"] for j in js)
    for j in js:
        code, r = app("weld", {"job": job, "refs": j["refs"], "out": j["out"], "schedule": 1})
        assert code == 200
        job["counter"] = r["counter"]
        job["setups"][0]["ops"].append(r["op"])
    code, r = app("via", {"job": job, "pos": [150, 75, 250]})
    job["counter"] = r["counter"]
    job["setups"][0]["ops"].insert(1, r["op"])
    code, r = app("plan", {"job": job})
    assert code == 200 and r["verify"]["ok"] and r["as"].startswith(".PROGRAM tee()")
    assert len(r["ops"]) == 2 and r["run"]["n"] > 50
    code, r = app("order", {"job": job, "setup": "S1"})
    assert code == 200 and [o["type"] for o in r["job"]["setups"][0]["ops"]] == ["weld", "via", "weld"]
    code, r = app("export", {"job": job})
    assert code == 200 and os.path.exists(r["path"])
    assert open(r["path"], "rb").read().count(b"\r\n") > 50
    code, r = app("job/open", {"name": os.path.basename(r["job"])})
    assert code == 200 and len(r["job"]["setups"][0]["ops"]) == 3


def test_export_with_errors_needs_force(app):
    code, r = app("sample", {"name": "tee.step"})
    job = r["job"]
    code, r = app("joints", {"job": job})
    for j in [j for j in r["joints"] if j["length"] > 200]:
        code, w = app("weld", {"job": job, "refs": j["refs"], "out": j["out"]})
        job["counter"] = w["counter"]
        job["setups"][0]["ops"].append(w["op"])
    code, v = app("via", {"job": job, "pos": [0, 0, 9000]})
    job["setups"][0]["ops"].append(v["op"])
    code, r = app("export", {"job": job})
    assert code == 400 and "still open" in r["error"]
    code, r = app("export", {"job": job, "force": True})
    assert code == 200 and "PAUSE" in r["as"]


def test_place_actions(app):
    code, r = app("sample", {"name": "tee.step"})
    job = r["job"]
    for a in ({"kind": "upright"}, {"kind": "flat"}, {"kind": "turn", "axis": "x", "deg": 90}, {"kind": "shift", "d": [1, 2, 3]},
              {"kind": "frame", "xyzoat": [10, 900, 100, 5, 0, 0]}, {"kind": "suggest"}):
        code, r = app("place", {"job": job, "setup": "S1", "action": a})
        assert code == 200, r
        job = r["job"]
    assert job["setups"][0]["place"]["measured"]
    code, r = app("setup/new", {"job": job, "copy": "S1"})
    assert r["id"] == "S2" and not r["job"]["setups"][1]["place"]["measured"]
    code, r = app("place", {"job": job, "setup": "S1", "action": {"kind": "nope"}})
    assert code == 400


def test_where_check_tells_base_height(app):
    q = [20, 10, -95, 30, -60, 45]
    for z0 in (0.0, 430.0):
        T = Arm(base_z0=z0).fk(q) @ Cell().T_tool
        code, r = app("where", {"jt": q, "xyzoat": xyzoat_from_T(T), "tool": Cell()["tool"]["xyzoat"]})
        assert code == 200 and r["ok"] and r["best"]["base_z0"] == z0 and r["best"]["mm"] < 1e-6
    code, r = app("where", {"jt": q, "xyzoat": [0, 0, 0, 0, 0, 0], "tool": None})
    assert not r["ok"]


def test_cell_is_saved_and_checked(app):
    code, st = app("state")
    c = st["cell"]
    c["motion"]["approach"] = 60
    code, r = app("cell", {"cell": c})
    assert code == 200 and json.load(open(app.root / "cell.json"))["motion"]["approach"] == 60
    c["robot"]["home"] = [0, 500, 0, 0, 0, 0]
    code, r = app("cell", {"cell": c})
    assert code == 400 and "home" in r["error"].lower()


def test_uploads(app):
    with open(app.root / "samples" / "tee.step", "rb") as f:
        data = f.read()
    code, r = app("upload?name=../../evil%20name.step", raw=data)
    assert code == 200 and (app.root / "work" / "evil name.step").exists()
    code, r = app("upload?name=a.exe", raw=b"x")
    assert code == 400
    code, r = app("upload?name=part.ipt", raw=b"x")
    assert code == 400 and "Autodesk" in r["error"]


def test_only_local_pages_may_call(app):
    for h in ({"Host": "evil.example"}, {"Origin": "https://evil.example"}):
        code, r = app("state", {}, headers=h)
        assert code == 403
    req = urllib.request.Request(app.base + "/..%2f..%2fserver.py")
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req)
    assert e.value.code == 404


def test_page_and_modules_are_served(app):
    for p, word in (("/", "cad2as"), ("/app.js", "import"), ("/viewer.js", "class Viewer"), ("/vendor/three.module.js", "export")):
        with urllib.request.urlopen(app.base + p) as r:
            assert r.status == 200 and word in r.read().decode()
