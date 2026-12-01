"""Saving, re-opening, and re-matching welds when the drawing is exported again."""
import json
import os
import subprocess
import sys

import numpy as np
import pytest

from cad2as import cad, job as J, joints
from cad2as.cad import CadError
from cad2as.cell import Cell
from shapes import samples

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.fixture()
def tee_step(tmp_path):
    p = str(tmp_path / "tee.step")
    samples.write_step(p, samples.t_joint())
    return p


def make(path):
    m = cad.load(path)
    js = [j for j in joints.find(m) if j.length > 200]
    job = J.new_job(m)
    for j in js:
        job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    return m, job


def test_step_names_survive(tee_step):
    m = cad.load(tee_step)
    assert [s.name for s in m.solids] == ["Base plate", "Web"]


def test_edges_are_found_again_after_reexport(tmp_path, tee_step):
    m, job = make(tee_step)
    want = [m.edge_signature(m.edges[o["refs"][0]["edge"]]) for o in job["setups"][0]["ops"]]
    job = json.loads(json.dumps(job))
    # the same parts in another order get different edge numbers
    p2 = str(tmp_path / "tee2.step")
    samples.write_step(p2, samples.t_joint()[::-1])
    m2 = cad.load(p2)
    notes = J.attach(job, m2)
    assert any("drawing changed" in n for n in notes)
    for o, w in zip(job["setups"][0]["ops"], want):
        e = m2.edges[o["refs"][0]["edge"]]
        assert np.allclose(e.at(e.length / 2)[0], w["mid"], atol=1e-3) and m2.solids[e.solid].name == w["solid"]


def test_missing_edge_is_reported(tmp_path, tee_step):
    m, job = make(tee_step)
    p2 = str(tmp_path / "other.step")
    samples.write_step(p2, samples.lap_joint())
    m2 = cad.load(p2)
    notes = J.attach(job, m2)
    assert any("no longer exists" in n for n in notes)
    from cad2as.plan import make_plan
    plan = make_plan(job, m2, Cell())
    assert any("no longer exists" in i.text for i in plan.errors)


def test_bad_job_files():
    for bad in ({}, {"format": "x"}, {"format": J.FORMAT, "setups": [{"name": "a"}]},
                {"format": J.FORMAT, "setups": [{"frame": {}, "place": {}, "ext": {}, "ops": [{"type": "boom", "id": "1"}]}]}):
        with pytest.raises(CadError):
            J.validate(bad)


@pytest.mark.parametrize("raw,want", [("Door-Frame 12", "doorfr"), ("7up", "up"), ("창틀", "job1"), ("", "job1"),
                                      ("HOME", "job1"), ("F01", "f01")])
def test_job_ids(raw, want):
    assert J.clean_id(raw) == want


def test_inventor_messages(tmp_path):
    for name, word in (("a.ipx", "not an Inventor part"), ("a.ipt", "can only be read by Autodesk"), ("a.idw", "no 3D model")):
        p = tmp_path / name
        p.write_bytes(b"x")
        with pytest.raises(CadError, match=word):
            cad.load(str(p))


def test_inventor_uses_step_next_to_it(tmp_path, tee_step):
    ipt = tmp_path / "tee.ipt"
    ipt.write_bytes(b"x")
    os.utime(ipt, (1, 1))
    m = cad.load(str(ipt))
    assert len(m.solids) == 2 and "tee.step" in m.note and m.source.endswith("tee.ipt")
    os.utime(tee_step, (2, 2))
    os.utime(ipt, (9e8, 9e8))
    with pytest.raises(CadError, match="older than"):
        cad.load(str(ipt))


def test_unreadable_step(tmp_path):
    p = tmp_path / "bad.step"
    p.write_text("not a step file")
    with pytest.raises(CadError):
        cad.load(str(p))


def test_cell_settings_are_checked():
    c = Cell({"schedules": [{"no": 1, "name": "x", "speed": 5000, "amps": 1, "volts": 1, "weave_mm": 0, "weave_hz": 0,
                             "crater_s": 0, "crater_a": 0, "crater_v": 0}]})
    assert any("speed" in p for p in c.problems())
    assert any("home" in p.lower() for p in Cell({"robot": {"home": [0, 200, 0, 0, 0, 0]}}).problems())
    assert Cell().problems() == []


def test_command_line(tmp_path, tee_step):
    m, job = make(tee_step)
    jp = tmp_path / "t.job.json"
    jp.write_text(json.dumps(job))
    run = lambda *a: subprocess.run([sys.executable, "-m", "cad2as", *a], cwd=ROOT, capture_output=True, text=True)
    r = run("generate", str(jp), "--cell", str(tmp_path / "none.json"))
    assert r.returncode == 0, r.stdout + r.stderr
    out = tmp_path / "t.as"
    assert out.exists() and out.read_bytes().startswith(b".PROGRAM ")
    r = run("check", str(out), "--axes", "9")
    assert r.returncode == 0 and "to be taught on the robot: tee.o1, tee.x1, tee.y1" in r.stdout
    r = run("joints", tee_step)
    assert r.returncode == 0 and "240.0 mm" in r.stdout
    r = run("joints", str(tmp_path / "missing.step"))
    assert r.returncode == 1 and "not found" in r.stderr
