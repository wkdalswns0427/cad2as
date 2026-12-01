import numpy as np
import pytest

from cad2as import job as J, joints
from cad2as.cell import Cell
from cad2as.plan import make_plan, sample_pass
from shapes import model, samples


@pytest.fixture(scope="module")
def frame_job():
    m = model(samples.window_frame())
    js = joints.find(m)
    job = J.new_job(m)
    cell = Cell()
    # everything that can be reached with the frame lying flat: not the underside, not the far outer corners
    far = lambda j: j.kind == "Outside corner" and j.poly[0][1] > 800
    up = [j for j in js if j.reachable and not j.one_body and j.bis[2] > -0.3 and not far(j) and "Hinge" not in
          "".join(m.solids[s].name for s in j.solids)]
    for j in up:
        job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis, schedule={"Fillet": 1, "Butt": 2}.get(j.kind, 3)))
    return m, job, cell, up


def test_reference_points_are_corners():
    m = model(samples.window_frame())
    o, x, y = J.suggest_reference(m)
    assert o[2] == x[2] == y[2] == 50.0
    assert np.allclose(o[:2], [0, 0]) and np.allclose(x[:2], [1200, 0]) and np.allclose(y[:2], [0, 900])


def test_default_places():
    m = model(samples.window_frame())
    for style in ("flat", "upright"):
        st = J.new_setup(m, 1)
        st["place"]["pose"] = J.default_place(m, style)
        T = J.place(st)
        assert abs(np.linalg.det(T[:3, :3]) - 1) < 1e-9
        n = T[:3, :3] @ [0, 0, 1]
        assert np.allclose(n, [0, 0, 1] if style == "flat" else [0, -1, 0], atol=1e-6)


def test_frame_measured_round_trip():
    m = model(samples.window_frame())
    st = J.new_setup(m, 1)
    w = [110, 830, 220, 1.5, 0.2, -0.4]
    J.set_frame_base(st, w)
    from cad2as.geom import T_from_xyzoat
    assert np.allclose(J.frame_base(st), T_from_xyzoat(w), atol=1e-3)
    assert st["place"]["measured"]


def test_whole_frame_plans(frame_job):
    m, job, cell, up = frame_job
    import time
    t = time.time()
    plan = make_plan(job, m, cell)
    dt = time.time() - t
    sp = plan.setups[0]
    welds = [w for k, w in sp.items if k == "weld"]
    assert len(welds) == len(up)
    reach = [i for i in plan.errors if "cannot run" in i.text]
    assert not reach, reach
    print(f"planned {len(welds)} welds in {dt:.1f}s; issues: {[ (i.level, i.where, i.text) for i in plan.issues if i.level != 'info']}")
    arm = cell.arm
    for w in welds:
        assert arm.within(w.Q).all()
        # the joint path really puts the wire tip on the seam
        tip = np.einsum("nij,jk->nik", arm.fk_batch(w.Q), cell.T_tool)
        pts = np.array([T[:3, 3] for T in sample_pass(w.passes[0].keys)])
        base = pts @ sp.T_bp[:3, :3].T + sp.T_bp[:3, 3]
        d = np.linalg.norm(tip[:, None, :3, 3] - base[None], axis=2).min(0)
        assert d.max() < 0.01
        # wire points into the joint: 8 deg push at most off the bisector
        for kind, T in w.passes[0].keys:
            assert T[:3, 2] @ -w.seam.out_mid > np.cos(np.radians(9))


def test_wrist_is_consistent_along_the_job(frame_job):
    m, job, cell, up = frame_job
    plan = make_plan(job, m, cell)
    welds = [w for k, w in plan.setups[0].items if k == "weld"]
    for w in welds:
        assert (np.sign(w.Q[:, 4]) == w.wrist).all()


def test_travel_angle_is_push():
    m = model(samples.t_joint())
    j = next(j for j in joints.find(m) if j.length > 200)
    job, cell = J.new_job(m), Cell()
    op = J.weld_op(job, m, j.refs, j.bis)
    op["travel"], op["work"] = 15, 0
    job["setups"][0]["ops"].append(op)
    w = next(w for k, w in make_plan(job, m, cell).setups[0].items if k == "weld")
    T = w.passes[0].keys[0][1]
    t = w.seam.mid_frame.t
    assert abs(T[:3, 2] @ t - np.sin(np.radians(15))) < 1e-6  # wire tip points the way it travels


def test_unreachable_is_an_error():
    m = model(samples.t_joint())
    j = next(j for j in joints.find(m) if j.length > 200)
    job, cell = J.new_job(m), Cell()
    job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    job["setups"][0]["place"]["pose"][1] += 3000
    plan = make_plan(job, m, cell)
    assert any("out of reach" in i.text for i in plan.errors)


def test_stitch_and_trim():
    m = model(samples.t_joint())
    j = next(j for j in joints.find(m) if j.length > 200)
    job, cell = J.new_job(m), Cell()
    op = J.weld_op(job, m, j.refs, j.bis)
    op["trim"], op["stitch"] = [10, 10], {"len": 30, "gap": 60}
    job["setups"][0]["ops"].append(op)
    w = next(w for k, w in make_plan(job, m, cell).setups[0].items if k == "weld")
    S = [p.S for p in w.passes]
    assert len(S) == 3 and abs(S[0][0] - 10) < 1e-9 and abs(S[-1][1] - 230) < 1e-9
    assert all(abs(b - a - 30) < 1e-9 for a, b in S)


def test_round_seam_plans():
    m = model(samples.tube_on_plate())
    j = next(j for j in joints.find(m) if j.reachable and j.closed and abs(j.length - 2 * np.pi * 30) < 0.1)
    job, cell = J.new_job(m), Cell()
    job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    plan = make_plan(job, m, cell)
    print([(i.level, i.text) for i in plan.issues])
    w = [w for k, w in plan.setups[0].items if k == "weld"]
    assert len(w) == 1 and w[0].ok
    kinds = [k for k, _ in w[0].passes[0].keys]
    assert kinds == ["start"] + ["mid", "arc"] * 4 + ["line"]  # four arcs + overlap


def test_collision_is_reported_and_trim_suggested():
    # inside corner with end walls: the nozzle hits the wall at both ends
    b = samples.box
    m = model([("Base", b(0, 0, 0, 120, 120, 8)), ("Back", b(0, 60, 8, 120, 8, 80)),
               ("Left", b(-8, 0, 0, 8, 120, 88)), ("Right", b(120, 0, 0, 8, 120, 88))])
    js = [j for j in joints.find(m) if j.kind == "Fillet" and abs(j.length - 120) < 1 and j.bis[1] < -0.5 and j.bis[2] > 0.5]
    job, cell = J.new_job(m), Cell()
    cell.data["schedules"][0]["travel"] = 0
    job["setups"][0]["ops"].append(J.weld_op(job, m, js[0].refs, js[0].bis))
    plan = make_plan(job, m, cell)
    msgs = [i for i in plan.issues if i.where == "w1"]
    assert msgs and msgs[0].fix and msgs[0].fix["kind"] == "trim"
    t = msgs[0].fix["trim"]
    assert 8 < t[0] < 25 and 8 < t[1] < 25
    job["setups"][0]["ops"][0]["trim"] = t
    plan = make_plan(job, m, cell)
    assert not [i for i in plan.issues if i.where == "w1" and i.level == "error"]


def test_far_outer_corner_is_refused():
    m = model(samples.window_frame())
    j = next(j for j in joints.find(m) if j.kind == "Outside corner" and j.reachable and j.poly[0][1] > 800)
    job, cell = J.new_job(m), Cell()
    job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    plan = make_plan(job, m, cell)
    assert any("cannot run this weld" in i.text for i in plan.errors)
    # turning the part half round brings it within reach
    from cad2as.geom import T_make, rotz, xyzoat_from_T
    T = J.place(job["setups"][0])
    c = T[:3, :3] @ ((m.lo + m.hi) / 2) + T[:3, 3]
    R = T_make(rotz(180), c - rotz(180) @ c)
    job["setups"][0]["place"]["pose"] = xyzoat_from_T(R @ T)
    plan = make_plan(job, m, cell)
    assert not any("cannot run this weld" in i.text for i in plan.errors)


def test_manual_waypoint_is_followed():
    m = model(samples.t_joint())
    js = [j for j in joints.find(m) if j.length > 200]
    job, cell = J.new_job(m), Cell()
    ops = job["setups"][0]["ops"]
    ops.append(J.weld_op(job, m, js[0].refs, js[0].bis))
    ops.append(J.via_op(job, [150, 75, 300]))
    ops.append(J.weld_op(job, m, js[1].refs, js[1].bis))
    plan = make_plan(job, m, cell)
    via = [v for k, v in plan.setups[0].items if k == "via" and not v.auto]
    assert len(via) == 1 and np.allclose(via[0].T[:3, 3], [150, 75, 300])
    i = [n for n, (k, v) in enumerate(plan.setups[0].items) if k == "weld"]
    between = plan.setups[0].items[i[0] + 1:i[1]]
    assert [k for k, _ in between] == ["via"]  # nothing is inserted next to the operator's own waypoint


def test_reference_corners_face_the_torch():
    m = model(samples.window_frame())
    flat = J.default_place(m, "flat")
    assert {p[2] for p in J.suggest_reference(m, None, flat)} == {50.0}
    from cad2as.geom import T_from_xyzoat, T_make, rotx, xyzoat_from_T
    over = xyzoat_from_T(T_make(rotx(180), [0, 2500, 400]) @ T_from_xyzoat(flat))
    assert {p[2] for p in J.suggest_reference(m, None, over)} == {0.0}
    up = J.default_place(m, "upright")      # its +Z face looks at the robot
    assert {p[2] for p in J.suggest_reference(m, None, up)} == {50.0}


def test_weld_position_names():
    m = model(samples.t_joint())
    j = next(j for j in joints.find(m) if j.length > 200)
    job, cell = J.new_job(m), Cell()
    job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    w = next(w for k, w in make_plan(job, m, cell).setups[0].items if k == "weld")
    assert w.stats["position"] == "horizontal"


def test_memo_gives_the_same_plan(frame_job):
    from cad2as import as_writer
    from cad2as.plan import Memo
    import datetime
    m, job, cell, up = frame_job
    now = datetime.datetime(2026, 1, 1)
    memo = Memo()
    a = as_writer.write(make_plan(job, m, cell, memo), now)[0]
    b = as_writer.write(make_plan(job, m, cell, memo), now)[0]
    c = as_writer.write(make_plan(job, m, cell), now)[0]
    assert a == b == c


def test_hop_between_stitches_is_checked():
    # a rib stands between two stitches: the straight hop would run the nozzle through it
    b = samples.box
    m = model([("Base", b(0, 0, 0, 300, 150, 10)), ("Web", b(30, 70, 10, 240, 10, 80)), ("Rib", b(147, 20, 10, 6, 50, 60))])
    js = [j for j in joints.find(m) if j.kind == "Fillet" and {m.solids[s].name for s in j.solids} == {"Base", "Web"}
          and j.bis[1] < 0 and j.length > 90]
    long = [r for j in js for r in j.refs]
    assert long
    job, cell = J.new_job(m), Cell()
    e = m.edges[long[0]["edge"]]
    op = J.weld_op(job, m, [{"edge": e.id}], js[0].bis)
    op["stitch"] = {"len": 60, "gap": 100}
    job["setups"][0]["ops"].append(op)
    plan = make_plan(job, m, cell)
    w = [w for k, w in plan.setups[0].items if k == "weld"]
    assert len(w) == 1 and len(w[0].passes) == 2
    assert w[0].gap < 0 and any(i.where == op["id"] and i.level == "error" for i in plan.issues)
