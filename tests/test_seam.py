import numpy as np
import pytest

from cad2as import joints
from cad2as.cad import CadError
from cad2as.seam import Seam
from shapes import model, samples


def test_line_seam_frames():
    m = model(samples.t_joint())
    j = next(j for j in joints.find(m) if j.length > 200 and j.poly[0][1] < 75)
    s = Seam(m, j.refs, out=j.bis)
    assert s.kind == "Fillet" and abs(s.length - 240) < 1e-6 and not s.closed
    k = s.keys(0, s.length)
    assert [q.kind for q in k] == ["start", "line"]
    for q in k:
        assert abs(q.f.out @ q.f.t) < 1e-9
        assert np.allclose(q.f.out, [0, -np.sqrt(0.5), np.sqrt(0.5)], atol=1e-6)
        sides = sorted([tuple(q.f.side0.round(6)), tuple(q.f.side1.round(6))])
        assert sides == [(0, -1, 0), (0, 0, 1)]
    r = Seam(m, j.refs, out=j.bis, reverse=True)
    assert np.allclose(r.keys(0, r.length)[0].f.P, k[-1].f.P)
    assert np.allclose(r.mid_frame.t, -s.mid_frame.t) and np.allclose(r.mid_frame.out, s.mid_frame.out)


def test_trim():
    m = model(samples.t_joint())
    j = next(j for j in joints.find(m) if j.length > 200)
    s = Seam(m, j.refs, out=j.bis)
    k = s.keys(10, 230)
    assert abs(np.linalg.norm(k[0].f.P - k[-1].f.P) - 220) < 1e-6
    with pytest.raises(CadError):
        s.keys(10, 10.1)


def test_circle_seam():
    m = model(samples.tube_on_plate())
    j = next(j for j in joints.find(m) if j.reachable and j.closed and abs(j.length - 2 * np.pi * 30) < 0.1)
    s = Seam(m, j.refs, out=j.bis)
    assert s.closed
    k = s.keys(0, s.length)
    assert [q.kind for q in k] == ["start"] + ["mid", "arc"] * 4
    for q in k:
        radial = (q.f.P - np.array([100, 100, 8])) / 30
        assert abs(np.linalg.norm(radial) - 1) < 1e-6
        assert np.allclose(q.f.out, (radial + [0, 0, 1]) / np.sqrt(2), atol=1e-4)
    # without circular moves: polyline within chord tolerance
    k = s.keys(0, s.length, arcs=False)
    for a, b in zip(k, k[1:]):
        mid = (a.f.P + b.f.P) / 2
        assert 30 - np.linalg.norm((mid - [100, 100, 8])[:2]) < 0.2


def test_manual_edge_without_joint():
    m = model([("Box", samples.box(0, 0, 0, 100, 50, 20))])
    e = next(e for e in m.edges if np.allclose(e.at(e.length / 2)[0], [50, 0, 20]))
    s = Seam(m, [{"edge": e.id}])
    assert s.kind == "Edge" and abs(s.angle - 270) < 1e-6
    assert np.allclose(s.out_mid, [0, -np.sqrt(0.5), np.sqrt(0.5)], atol=1e-6)


def test_corner_chain_blends():
    # three fillet edges around the end of the web, welded in one go
    m = model(samples.t_joint())
    js = [j for j in joints.find(m) if j.reachable]
    ends = [j for j in js if abs(j.length - 10) < 0.1]
    longs = [j for j in js if j.length > 200]
    e = ends[0]
    touching = [j for j in longs]
    refs = touching[0].refs + e.refs + touching[1].refs
    s = Seam(m, refs)
    assert abs(s.length - 490) < 1e-6
    k = s.keys(0, s.length, blend=4.0)
    assert k[0].kind == "start" and len(k) >= 8
    S = [q.S for q in k]
    assert all(b >= a - 1e-9 for a, b in zip(S, S[1:]))
    # orientation changes at most ~45 deg per step and the corner points themselves are on the path
    for a, b in zip(k, k[1:]):
        assert np.degrees(np.arccos(np.clip(a.f.out @ b.f.out, -1, 1))) < 50
    for c in (240, 250):
        assert min(abs(q.S - c) for q in k) < 1e-6


def test_disconnected_edges_rejected():
    m = model(samples.t_joint())
    longs = [j for j in joints.find(m) if j.length > 200]
    with pytest.raises(CadError):
        Seam(m, longs[0].refs + longs[1].refs)


def test_seam_ends_touching_other_bodies_still_have_frames():
    m = model(samples.window_frame())
    js = [j for j in joints.find(m) if j.reachable and j.kind == "Fillet" and abs(j.length - 50) < 0.1]
    for j in js:
        s = Seam(m, j.refs, out=j.bis)
        for q in s.keys(0, s.length):
            assert np.allclose(q.f.out, j.bis, atol=1e-6)
