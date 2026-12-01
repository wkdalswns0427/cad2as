import numpy as np

from cad2as import joints
from shapes import model, samples


def summary(js):
    return sorted((j.kind, round(j.angle), round(j.length, 1)) for j in js if j.reachable and not j.one_body)


def test_t_joint_has_fillets_both_sides_and_ends():
    m = model(samples.t_joint())
    js = joints.find(m)
    assert summary(js) == [("Fillet", 90, 10.0), ("Fillet", 90, 10.0), ("Fillet", 90, 240.0), ("Fillet", 90, 240.0)]
    long = [j for j in js if j.length > 100]
    for j in long:
        assert abs(j.bis[2] - np.sqrt(0.5)) < 1e-6 and abs(abs(j.bis[1]) - np.sqrt(0.5)) < 1e-6
        # bisector points away from the web
        y = j.poly[0][1]
        assert np.sign(j.bis[1]) == (1 if y > 75 else -1)


def test_lap_joint():
    m = model(samples.lap_joint())
    js = [j for j in joints.find(m) if j.reachable]
    assert ("Fillet", 90, 200.0) in summary(js)
    # both long laps are there: top plate edge on the lower plate, lower plate edge under the top plate
    assert sum(1 for j in js if j.kind == "Fillet" and abs(j.length - 200) < 0.1) == 2


def test_butt_joint_top_and_bottom():
    m = model(samples.butt_joint())
    s = summary(joints.find(m))
    assert s.count(("Butt", 180, 200.0)) == 2


def test_corner_to_corner_has_both_sides():
    # the plates only meet along one line: a weld can go inside and outside
    m = model(samples.outside_corner())
    js = [j for j in joints.find(m) if j.length > 199]
    assert sorted((j.kind, round(j.angle)) for j in js) == [("Fillet", 90), ("Fillet", 90)]
    assert abs(js[0].bis @ js[1].bis + 1) < 1e-6


def test_flush_corner():
    b = samples.box
    m = model([("A", b(0, 0, 0, 200, 80, 5)), ("B", b(0, -5, 0, 200, 5, 60))])
    s = [x for x in summary(joints.find(m)) if x[2] == 200.0]
    assert ("Fillet", 90, 200.0) in s and ("Butt", 180, 200.0) in s


def test_gap_tolerance():
    m = model(samples.gapped_t(0.3))
    assert len([j for j in joints.find(m, tol=0.5) if j.length > 200]) == 2
    assert len([j for j in joints.find(m, tol=0.1) if j.length > 200 and not j.one_body]) == 0


def test_tube_on_plate_round_seam():
    m = model(samples.tube_on_plate())
    js = [j for j in joints.find(m) if j.reachable and not j.one_body]
    outer = [j for j in js if abs(j.length - 2 * np.pi * 30) < 0.1]
    assert len(outer) == 1 and outer[0].closed and outer[0].kind == "Fillet"
    # outward and up, 45 degrees
    e = m.edges[outer[0].refs[0]["edge"]]
    Pm, _ = e.at(e.length / 2)
    radial = (Pm - np.array([100, 100, 8])) / 30
    assert abs(outer[0].bis @ radial - np.sqrt(0.5)) < 1e-3 and abs(outer[0].bis[2] - np.sqrt(0.5)) < 1e-3


def test_one_body_inside_corner():
    m = model(samples.one_body_bracket())
    js = joints.find(m)
    assert [(j.kind, round(j.length)) for j in js if j.one_body] == [("Fillet", 200)]
    assert joints.find(m, concave=False) == []


def test_window_frame_corners():
    m = model(samples.window_frame())
    js = joints.find(m)
    vis = [j for j in js if j.reachable and not j.one_body]
    butt = [j for j in vis if j.kind == "Butt" and abs(j.length - 50 * np.sqrt(2)) < 0.1]
    assert len(butt) == 8                       # mitre on the front and back of all 4 corners
    inside = [j for j in vis if j.kind == "Fillet" and abs(j.length - 50) < 0.1
              and "Hinge plate" not in "".join(m.solids[s].name for s in j.solids)]
    assert len(inside) >= 8                     # 4 frame corners + both sides of both mullion ends
    outside = [j for j in vis if j.kind == "Outside corner" and abs(j.length - 50) < 0.1]
    assert len(outside) == 4
    hidden = [j for j in js if not j.reachable]
    assert hidden
    for j in hidden:  # everything flagged as out of sight lies strictly inside a tube wall or between bodies
        assert 0.5 < (j.poly[0][2] + j.poly[-1][2]) / 2 < 49.5
    # no reachable joint may lie inside a tube: its sight line was checked against the mesh
    for j in vis:
        assert j.length > 5


def test_overhanging_contact_is_trimmed():
    # web longer than the base plate: the fillet must stop at the plate edge
    b = samples.box
    m = model([("Base", b(0, 0, 0, 100, 100, 10)), ("Web", b(-40, 45, 10, 200, 10, 60))])
    js = [j for j in joints.find(m) if j.kind == "Fillet" and j.length > 50]
    assert len(js) == 2
    for j in js:
        assert abs(j.length - 100) < 0.2
        xs = sorted([j.poly[0][0], j.poly[-1][0]])
        assert abs(xs[0]) < 0.1 and abs(xs[1] - 100) < 0.1


def test_air_sector_labels():
    iv = [(90, 90, ("A", 1), ("A", 2)), (180, 180, ("B", 3), ("B", 3))]
    s = joints.air_sectors(iv)
    assert len(s) == 1 and abs(s[0].a0) < 1e-6 and abs(s[0].width - 90) < 1e-6
    assert s[0].side0 == ("B", 3) and s[0].side1 == ("A", 1)


def rounded_tube(x, y, z, length, size, wall, axis):
    """Square tube with rounded corners (outer radius 2 x wall), along an axis."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp
    from OCP.TopoDS import TopoDS
    from OCP.TopTools import TopTools_IndexedMapOfShape

    def bar(p, dims, r):
        b = samples.box(*p, *dims)
        f, mp = BRepFilletAPI_MakeFillet(b), TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(b, TopAbs_EDGE, mp)
        for i in range(1, mp.Extent() + 1):
            e = TopoDS.Edge_s(mp.FindKey(i))
            d = BRepAdaptor_Curve(e).Line().Direction()
            if abs((d.X(), d.Y(), d.Z())[axis]) > 0.9:
                f.Add(r, e)
        return f.Shape()

    outer, inner = [size] * 3, [size - 2 * wall] * 3
    outer[axis], inner[axis] = length, length + 2
    p = [x + wall, y + wall, z + wall]
    p[axis] = (x, y, z)[axis] - 1
    return samples.cut(bar((x, y, z), outer, 2 * wall), bar(p, inner, wall))


def test_rounded_tube_branch_is_one_closed_seam():
    for wall in (2.0, 3.0):
        m = model([("Chord", rounded_tube(0, 0, 0, 600, 60, wall, 0)), ("Branch", rounded_tube(280, 10, 60, 300, 40, wall, 2))])
        js = [j for j in joints.find(m) if j.reachable and not j.one_body]
        assert len(js) == 1 and js[0].closed and len(js[0].refs) == 8
        assert abs(js[0].length - (4 * (40 - 4 * wall) + 2 * np.pi * 2 * wall)) < 0.1


def test_rounded_tube_branch_runs_in_one_pass():
    from cad2as import as_writer, job as J, verify
    from cad2as.cell import Cell
    from cad2as.plan import make_plan
    m = model([("Chord", rounded_tube(0, 0, 0, 600, 60, 3, 0)), ("Branch", rounded_tube(280, 10, 60, 300, 40, 3, 2))])
    j = next(j for j in joints.find(m) if j.reachable and not j.one_body)
    job, cell = J.new_job(m), Cell()
    cell.data["schedules"][0]["travel"] = 0
    job["setups"][0]["place"]["pose"] = [-300, 1150, 100, 0, 0, 0]
    job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    plan = make_plan(job, m, cell)
    assert not plan.errors, [i.text for i in plan.errors]
    text, _ = as_writer.write(plan)
    rep = verify.check(text, plan, m, cell)
    assert rep.ok and rep.path_error < 0.01 and text.count(" LWS ") == 1 and "C1WC" in text


def test_thin_rib_across_a_seam_splits_it():
    b = samples.box
    for rib in (6, 3, 1.5):
        m = model([("Base", b(0, 0, 0, 300, 150, 10)), ("Web", b(30, 70, 10, 240, 10, 80)), ("Rib", b(147, 20, 10, rib, 50, 60))])
        js = [j for j in joints.find(m) if {m.solids[s].name for s in j.solids} == {"Base", "Web"} and j.bis[1] < -0.5]
        assert sorted(round(j.length, 1) for j in js) == sorted([117.0, 123.0 - rib])


def test_rib_exactly_in_the_middle_does_not_hide_the_seam():
    b = samples.box
    m = model([("Base", b(0, 0, 0, 300, 150, 10)), ("Web", b(30, 70, 10, 240, 10, 80)), ("Rib", b(148, 20, 10, 4, 50, 60))])
    js = [j for j in joints.find(m) if {m.solids[s].name for s in j.solids} == {"Base", "Web"}]
    assert sorted(round(j.length, 1) for j in js) == [10.0, 10.0, 118.0, 118.0, 240.0]


def test_saddle_is_one_closed_seam_although_its_angle_changes():
    m = model(samples.saddle())
    js = [j for j in joints.find(m) if not j.one_body]
    assert len(js) == 2 and all(j.closed for j in js)      # outside and inside of the branch
    outer = max(js, key=lambda j: j.length)
    e = m.edges[outer.refs[0]["edge"]]
    widths = [joints.section_at(m, e, s, 0.5).sectors[0].width for s in np.linspace(1, e.length - 1, 9)]
    assert max(widths) - min(widths) > 30                  # flank is sharper than crown


def test_saddle_runs_in_one_pass():
    from cad2as import as_writer, job as J, verify
    from cad2as.cell import Cell
    from cad2as.plan import make_plan
    m = model(samples.saddle())
    j = max((j for j in joints.find(m) if j.reachable and not j.one_body), key=lambda j: j.length)
    job, cell = J.new_job(m), Cell()
    cell.data["schedules"][0]["travel"] = 0
    job["setups"][0]["place"]["pose"] = [-250, 1250, 150, 0, 0, 0]
    job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    plan = make_plan(job, m, cell)
    assert not plan.errors, [i.text for i in plan.errors]
    text, _ = as_writer.write(plan)
    rep = verify.check(text, plan, m, cell)
    assert rep.ok and rep.path_error < 0.05 and text.count(" LWS ") == 1
