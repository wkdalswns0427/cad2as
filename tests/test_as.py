"""The AS file: what it says, what it does, and what it refuses to do."""
import re

import numpy as np
import pytest

from cad2as import as_lang, as_writer, job as J, joints, verify
from cad2as.cell import Cell
from cad2as.geom import T_from_xyzoat, T_make, rotz
from cad2as.plan import make_plan
from shapes import model, samples


def build(parts, pick=None, cell=None, jid="f01", edit=None):
    m = model(parts)
    js = [j for j in joints.find(m) if j.reachable and not j.one_body]
    if pick:
        js = [j for j in js if pick(j)]
    job, cell = J.new_job(m), cell or Cell()
    job["id"] = jid
    for j in js:
        job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    if edit:
        edit(job, m)
    plan = make_plan(job, m, cell)
    text, mp = as_writer.write(plan)
    return m, job, cell, plan, text


@pytest.fixture(scope="module")
def tee():
    return build(samples.t_joint(), lambda j: j.length > 200)


@pytest.fixture(scope="module")
def frame():
    far = lambda j: j.kind == "Outside corner" and j.poly[0][1] > 800
    return build(samples.window_frame(), lambda j: j.bis[2] > -0.3 and not far(j) and 49 < j.length < 71)


def arcs(vm):
    out, cur = [], None
    for s in vm.samples:
        if s.arc:
            cur = (cur or []) + [s]
        elif cur:
            out.append(cur)
            cur = None
    return out


# ---- what the file says ---------------------------------------------------------

@pytest.mark.parametrize("fix", ["tee", "frame"])
def test_lint_clean_and_verified(fix, request):
    m, job, cell, plan, text = request.getfixturevalue(fix)
    assert not [i.text for i in plan.errors]
    rep = verify.check(text, plan, m, cell)
    assert rep.lint == [] and rep.errors == []
    assert rep.path_error < 0.01 and rep.angle_error < 0.01
    assert rep.min_gap > 0.9
    assert rep.arc_time > 0


def test_file_is_plain_ascii_crlf(tee):
    text = tee[4]
    text.encode("ascii")
    assert text.count("\r\n") == text.count("\n")
    assert max(len(x) for x in text.split("\r\n")) <= 120
    assert not [x for x in text.split("\r\n") if x.strip().startswith(".") and
                not re.match(r"^\.(PROGRAM|END|TRANS)", x)]


def test_korean_title_becomes_ascii():
    def edit(job, m):
        job["title"] = "창틀 용접 A"
        job["setups"][0]["ops"][0]["name"] = "모서리 1"
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    text.encode("ascii")
    assert as_lang.lint(text, cell.n_ext, verify.taught_names(job)) == []


def test_every_pose_row_has_all_axes(tee):
    m, job, cell, plan, text = tee
    f = as_lang.parse(text)
    assert all(len(v) == 9 for v in f.trans.values())


def test_taught_data_is_never_in_the_file(tee):
    m, job, cell, plan, text = tee
    f = as_lang.parse(text)
    for n in f.trans:
        assert not re.match(r"^f01\.(o|x|y|wf)\d", n)
    assert not f.reals and not f.joints


def test_weld_instructions_match_the_arc_manual(tee):
    text = tee[4]
    assert re.search(r"^  W1SET 1 = 50,150,19.5,0,0,0$", text.replace("\r", ""), re.M)
    assert re.search(r"^  W2SET 1 = 0.4,110,17.5$", text.replace("\r", ""), re.M)
    assert re.search(r"^    LWS f01.wf1\+f01.p1\[1\]$", text.replace("\r", ""), re.M)
    assert re.search(r"^    LWE f01.wf1\+f01.p1\[2\],1,1$", text.replace("\r", ""), re.M)
    assert "ARC ON" not in text       # the pendant decides about the arc, never the file


def test_round_seam_uses_circular_weld_moves():
    m, job, cell, plan, text = build(samples.tube_on_plate(), lambda j: j.closed and abs(j.length - 188.5) < 0.1)
    body = text.replace("\r", "")
    ops = re.findall(r"^    (LWS|LWC|LWE|C1WC|C2WC|C2WE) ", body, re.M)
    # four 90 degree arcs, then a short straight overlap
    assert ops == ["LWS"] + ["C1WC", "C2WC"] * 4 + ["LWE"]
    rep = verify.check(text, plan, m, cell)
    assert rep.ok, (rep.lint, rep.errors)
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal"), vm.run("f01")
    P = np.array([s.T[:3, 3] for s in arcs(vm)[0]])
    Tbp = J.place(job["setups"][0])
    local = (P - Tbp[:3, 3]) @ Tbp[:3, :3]
    assert np.abs(np.linalg.norm(local[:, :2] - 100, axis=1) - 30).max() < 0.12    # the overlap is a 5 mm chord
    assert np.abs(local[:, 2] - 8).max() < 0.005


def test_round_seam_without_circular_option():
    cell = Cell({"process": {"circular": False}})
    m, job, cell, plan, text = build(samples.tube_on_plate(), lambda j: j.closed and abs(j.length - 188.5) < 0.1, cell)
    assert "C1WC" not in text and verify.check(text, plan, m, cell).ok


# ---- what it does -----------------------------------------------------------------

def test_weld_path_lies_on_the_drawing(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell)
    assert vm.run("f01.cal") == "finished" and vm.run("f01") == "finished"
    runs = arcs(vm)
    assert len(runs) == 2
    Tbp = J.place(job["setups"][0])
    for r in runs:
        P = (np.array([s.T[:3, 3] for s in r]) - Tbp[:3, 3]) @ Tbp[:3, :3]
        assert np.abs(P[:, 2] - 10).max() < 1e-3                    # on the base plate
        assert min(np.abs(P[:, 1] - 70).max(), np.abs(P[:, 1] - 80).max()) < 1e-3  # at the web
        assert abs(P[:, 0].min() - 30) < 0.01 and abs(P[:, 0].max() - 270) < 0.01
        speed = np.linalg.norm(np.diff(P, axis=0), axis=1).sum() / (r[-1].t - r[0].t)
        assert abs(speed * 60 / 10 - 50) < 1                         # 50 cm/min from W1SET


def test_part_moved_on_the_table_is_followed(tee):
    """The same file, corners taught somewhere else: welds must follow the part."""
    m, job, cell, plan, text = tee
    T = J.place(job["setups"][0])
    moved = T_make(rotz(17.0), [80, 120, -60]) @ T
    moved[:3, 3] = [T[0, 3] + 60, T[1, 3] + 40, T[2, 3] + 35]
    moved[:3, :3] = rotz(9.0) @ T[:3, :3]
    vm = verify.make_vm(text, job, cell, place=moved)
    assert vm.run("f01.cal") == "finished" and vm.run("f01") == "finished"
    for r in arcs(vm):
        P = (np.array([s.T[:3, 3] for s in r]) - moved[:3, 3]) @ moved[:3, :3]
        assert np.abs(P[:, 2] - 10).max() < 2e-3
        w = np.array([s.T[:3, 2] for s in r]) @ moved[:3, :3]
        assert w[:, 2].max() < -0.65 and np.abs(np.abs(w[:, 1]) - 0.70).max() < 0.02


def test_proof_run_never_welds_and_stays_off(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal")
    n0 = len(vm.samples)
    assert vm.run("f01.prf") == "finished"
    assert not any(s.arc for s in vm.samples)
    Tbp = J.place(job["setups"][0])
    P = (np.array([s.T[:3, 3] for s in vm.samples[n0:]]) - Tbp[:3, 3]) @ Tbp[:3, :3]
    on = (np.abs(P[:, 2] - 10) < 2) & (P[:, 0] > 25) & (P[:, 0] < 275)
    assert not on.any()
    d = np.minimum(np.hypot(P[:, 1] - 70, P[:, 2] - 10), np.hypot(P[:, 1] - 80, P[:, 2] - 10))
    assert abs(d[(P[:, 0] > 40) & (P[:, 0] < 260)].min() - 10) < 0.2
    # a single weld started afterwards only repeats what was proven
    assert vm.run("f01.w1") == "finished" and not any(s.arc for s in vm.samples)
    assert vm.run("f01") == "finished" and any(s.arc for s in vm.samples)
    assert vm.run("f01.w1") == "finished" and vm.samples[-1].prog == "f01.w1" and len(arcs(vm)) == 3


def test_external_axes_are_held(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell, ext=[2345.6, 88.8, -12.3])
    vm.run("f01.cal"), vm.run("f01")
    assert vm.ext == [2345.6, 88.8, -12.3] and not vm.ext_log


def test_interpreter_would_notice_external_axes_moving(tee):
    """Guard for the guard: without the hold lines the track would run to 0."""
    m, job, cell, plan, text = tee
    bad = re.sub(r"    POINT/EXT [^\r]*\r\n", "", text)
    vm = verify.make_vm(bad, job, cell, ext=[2345.6, 88.8, -12.3])
    vm.run("f01.cal"), vm.run("f01")
    assert vm.ext_log and vm.ext_log[0][2] == [0.0, 0.0, 0.0]


def test_single_weld_can_be_run_alone(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell, ext=[777.0, 1, 2])
    vm.run("f01.cal")
    vm.reals["f01.dry"] = 0
    assert vm.run("f01.w2") == "finished"
    assert len(arcs(vm)) == 1 and not vm.ext_log


def test_six_axis_robot():
    cell = Cell({"robot": {"axes": 6}})
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, cell)
    assert "POINT/EXT" not in text and "DECOMPOSE" not in text
    assert "JMOVE #PPOINT(0,-20,-110,0,-50,0)\r\n" in text
    rep = verify.check(text, plan, m, cell)
    assert rep.ok, (rep.lint, rep.errors)


def test_set_external_axes_moves_only_at_home():
    def edit(job, m):
        job["setups"][0]["ext"] = {"mode": "set", "values": [1500, 45, 0]}
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    vm = verify.make_vm(text, job, cell, ext=[200, 0, 0])
    vm.run("f01.cal")
    assert vm.run("f01") == "finished"
    assert len(vm.ext_log) == 1 and vm.ext_log[0][0][0] == "f01.run" and vm.ext == [1500, 45, 0]
    # a single weld does not start while the track is somewhere else
    vm = verify.make_vm(text, job, cell, ext=[200, 0, 0])
    vm.run("f01.cal")
    vm.reals["f01.dry"] = 0
    n = len(vm.samples)
    assert "waiting at PAUSE in f01.chk1" in vm.run("f01.w1") and len(vm.samples) == n
    assert any("JT7 is at 200.000, the corners were touched at 1500.000" in x for x in vm.output)


def test_two_setups_pause_between():
    def edit(job, m):
        st = J.new_setup(m, 2)
        st["ops"] = [job["setups"][0]["ops"].pop()]
        job["setups"].append(st)
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    vm = verify.make_vm(text, job, cell)
    assert vm.run("f01.cal") == "finished"
    vm.output.clear()
    assert vm.run("f01") == "finished"
    assert any("prepare Setup 2" in x for x in vm.output)
    assert {x.setup for x in vm.samples} >= {1, 2}
    assert verify.check(text, plan, m, cell).ok


# ---- where the track and positioners stood while the corners were touched -----------

@pytest.mark.parametrize("now,ok", [
    ([500, 10, 20], True), ([500.4, 10.04, 19.96], True), ([501, 10, 20], False), ([499, 10, 20], False),
    ([500, 10.1, 20], False), ([500, 10, 19.9], False), ([0, 0, 0], False)])
def test_moved_track_or_positioner_is_caught(tee, now, ok):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell, ext=[500, 10, 20])
    assert vm.run("f01.cal") == "finished"
    vm.ext = list(now)
    end = vm.run("f01")
    if ok:
        assert end == "finished" and len(arcs(vm)) == 2 and not vm.ext_log
    else:
        assert "waiting at PAUSE in f01.chk1" in end
        assert not any(s.arc for s in vm.samples) and {s.prog for s in vm.samples[1:]} == {"f01.run"}
        assert not vm.ext_log


def test_positioner_that_does_not_hold_the_part_is_ignored():
    def edit(job, m):
        job["setups"][0]["ext"]["ignore"] = [9]
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    assert "f01.e1[9] = DEXT(f01.o1,9)" in text and "f01.x[9]-" not in text and "f01.x[8]-" in text
    assert verify.check(text, plan, m, cell).ok
    vm = verify.make_vm(text, job, cell, ext=[500, 10, 20])
    vm.trans["f01.x1"][1][2] += 5                    # it may even move while touching
    assert vm.run("f01.cal") == "finished"
    vm.ext = [500, 10, 95]
    assert vm.run("f01") == "finished" and len(arcs(vm)) == 2 and not vm.ext_log
    vm.ext = [500, 11, 95]
    assert "waiting" in vm.run("f01")
    # ignoring all of them leaves nothing to wait for
    job["setups"][0]["ext"]["ignore"] = [7, 8, 9]
    text, _ = as_writer.write(make_plan(job, m, cell))
    assert "WHILE" not in text
    # an axis the program drives itself is always checked
    job["setups"][0]["ext"].update(mode="set", values=[100, 0, 0])
    text, _ = as_writer.write(make_plan(job, m, cell))
    assert "f01.x[9]-f01.e1[9]" in text


def test_operator_moves_the_track_back_and_continues(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell, ext=[500, 10, 20])
    vm.run("f01.cal")
    vm.ext = [700, 10, 20]
    vm.on_pause = lambda v: setattr(v, "ext", [500, 10, 20])
    assert vm.run("f01") == "finished"
    assert len(arcs(vm)) == 2 and not vm.ext_log      # and nothing drives the track back to 700 afterwards
    assert sum("JT7 is at 700.000, the corners were touched at 500.000" in x for x in vm.output) == 1


def test_track_moved_between_two_corners_is_caught(tee):
    m, job, cell, plan, text = tee
    for c in "xy":
        for k, jt in enumerate((7, 8, 9)):
            vm = verify.make_vm(text, job, cell, ext=[500, 10, 20])
            T, e = vm.trans[f"f01.{c}1"]
            e[k] += 1.0
            assert "halted" in vm.run("f01.cal")
            assert vm.output[-1] == f"f01 STOP: JT{jt} moved while the corners of setup 1 were touched"
            assert "f01.wf1" not in vm.trans


def test_corners_must_be_touched_where_the_setup_will_stand():
    def edit(job, m):
        job["setups"][0]["ext"] = {"mode": "set", "values": [1500, -45, 0]}
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    vm = verify.make_vm(text, job, cell, ext=[200, 0, 0])
    assert vm.run("f01.cal") == "finished"
    for c in "oxy":
        vm.trans[f"f01.{c}1"][1][1] = 0.0
    assert "halted" in vm.run("f01.cal")
    assert vm.output[-1] == "f01 STOP: touch the corners of setup 1 with JT8 at -45"


def test_failed_check_takes_back_an_earlier_teaching(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal")
    vm.trans["f01.x1"][0][:3, 3] += [8, 0, 0]
    assert "halted" in vm.run("f01.cal")
    assert "halted" in vm.run("f01") and "teach setup 1" in vm.output[-1]
    assert not any(s.arc for s in vm.samples)


def test_positioner_turned_between_two_setups():
    def edit(job, m):
        st = J.new_setup(m, 2)
        st["ops"] = [job["setups"][0]["ops"].pop()]
        job["setups"].append(st)
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)

    def taught():
        vm = verify.make_vm(text, job, cell, ext=[300, 0, 0])
        for c in "oxy":
            vm.trans[f"f01.{c}2"][1][1] = 180.0       # setup 2 was touched with the positioner turned
        assert vm.run("f01.cal") == "finished"
        return vm

    vm = taught()
    vm.on_pause = lambda v: setattr(v, "ext", [300, 180.02, 0])
    assert vm.run("f01") == "finished" and len(arcs(vm)) == 2 and not vm.ext_log
    vm = taught()                                     # one degree short, then corrected
    stops = iter([179.0, 180.0])
    vm.on_pause = lambda v: setattr(v, "ext", [300, next(stops), 0])
    assert vm.run("f01") == "finished" and len(arcs(vm)) == 2
    assert any("JT8 is at 179.000, the corners were touched at 180.000" in x for x in vm.output)
    vm = taught()                                     # not turned at all
    assert "waiting at PAUSE in f01.chk2" in vm.run("f01") and len(arcs(vm)) == 1


# ---- what it refuses --------------------------------------------------------------

def test_wrong_tool_stops_before_moving(tee):
    m, job, cell, plan, text = tee
    for wrong in ([0, 35.9, 560, 90, 21.8, -90], [0, 35.9, 544.9, 90, 25, -90], [0, 35.9, 544.9, 90, 21.8, 90],
                  [0, 0, 0, 0, 0, 0]):
        vm = verify.make_vm(text, job, cell, tool=T_from_xyzoat(wrong))
        n = len(vm.samples)
        assert "halted" in vm.run("f01.cal")
        assert "TOOL" in vm.output[-1] and len(vm.samples) == n
        vm2 = verify.make_vm(text, job, cell)
        vm2.run("f01.cal")
        vm2.tool = T_from_xyzoat(wrong)
        n = len(vm2.samples)
        assert "halted" in vm2.run("f01") and len(vm2.samples) == n


def test_small_tool_difference_is_tolerated(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell, tool=T_from_xyzoat([0.5, 36.2, 545.4, 90, 22.1, -90]))
    assert vm.run("f01.cal") == "finished"


def test_untaught_frame_stops_before_any_weld(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell)
    with pytest.raises(as_lang.ASError, match="sig1 is not defined"):
        vm.run("f01")
    assert not any(s.arc for s in vm.samples)
    # it only ever moved to the home pose
    assert all(s.prog == "f01.run" for s in vm.samples[1:])


def test_wrong_corner_taught_is_caught(tee):
    m, job, cell, plan, text = tee
    vm = verify.make_vm(text, job, cell)
    T, e = vm.trans["f01.x1"]
    T[:3, 3] += [8, 0, 0]
    assert "halted" in vm.run("f01.cal")
    assert "do not match the drawing" in vm.output[-1]
    assert "f01.wf1" not in vm.trans


def test_changed_reference_corners_need_new_teaching(tee):
    m, job, cell, plan, text = tee
    import copy
    job2 = copy.deepcopy(job)
    job2["setups"][0]["frame"]["y"] = [300.0, 150.0, 10.0]
    text2, _ = as_writer.write(make_plan(job2, m, cell))
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal")
    new = verify.make_vm(text2, job2, cell)
    new.reals["f01.sig1"] = vm.reals["f01.sig1"]        # left over on the controller
    new.trans["f01.wf1"] = vm.trans["f01.wf1"]
    assert "halted" in new.run("f01")
    assert "teach setup 1" in new.output[-1]


def test_planning_errors_make_the_program_pause():
    def edit(job, m):
        job["setups"][0]["ops"].append(J.via_op(job, [0, 0, 5000]))
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    assert plan.errors and "PLANNING ERRORS" in text and "  PAUSE\r\n" in text


# ---- the linter itself ---------------------------------------------------------------

HEAD = ".PROGRAM a()\r\n"
TAIL = ".END\r\n.TRANS\r\np 0 0 0 0 0 0\r\nq 1 0 0 0 0 0\r\nr 1 1 0 0 0 0\r\n.END\r\n"
W = "  W1SET 1 = 50,150,20,0,0,0\r\n  W2SET 1 = 1,100,18\r\n"


@pytest.mark.parametrize("body,hit", [
    (W + "  LWS p\r\n  LWE q,1,1\r\n", None),
    (W + "  LWS p\r\n  LWC q,1\r\n", "never ended"),
    (W + "  LMOVE p\r\n  LWC q,1\r\n", "without LWS"),
    (W + "  LWS p\r\n  LMOVE q\r\n  LWE r,1,1\r\n", "between weld start and weld end"),
    ("  LWS p\r\n  LWE q,1,1\r\n", "never set"),
    (W + "  LWS p\r\n  LWE q,21,1\r\n", "not 1 to 20"),
    ("  W1SET 1 = 5000,150,20,0,0,0\r\n", "outside"),
    (W + "  LWS p\r\n  C1WC q,1\r\n  LWE r,1,1\r\n", "after a circular midpoint"),
    (W + "  LWS p\r\n  C2WE r,1,1\r\n", "without a C1"),
    ("  LMOVE p\r\n  POINT q = r\r\n  LMOVE q\r\n", "put BREAK"),
    ("  LMOVE p\r\n  BREAK\r\n  POINT q = r\r\n  LMOVE q\r\n", None),
    ("  LMOVE nowhere\r\n", "never defined"),
    ("  CALL b\r\n", "not in the file"),
    ("  IF 1 THEN\r\n  LMOVE p\r\n", "IF without END"),
    ("  LMOOVE p\r\n", "not an instruction"),
    ("  ACCURACY 0.2 ALWAYS\r\n", "below 1"),
    ("  SPEED 100 MM/S ALWAYS\r\n  SPEED 20 ALWAYS\r\n  SPEED 5\r\n", None),
    ("  SIGNAL 5000\r\n", "signal"),
    ("  RUNMASK 7,1\r\n  SIGNAL 7\r\n  RUNMASK -7\r\n", None),
    ("  RUNMASK x\r\n", "cannot read RUNMASK"),
    ("  a = 1\r\n  WHILE a==1 DO\r\n  a = 0\r\n  END\r\n", None),
    ("  a = 1\r\n  WHILE a==1\r\n  a = 0\r\n  END\r\n", "WHILE without DO"),
    ("  a = 1\r\n  WHILE a==1 DO\r\n  a = 0\r\n", "WHILE without END"),
    ("  a = 1\r\n  WHILE a==1 DO\r\n  LMOVE p\r\n  POINT q = r\r\n  LMOVE q\r\n  END\r\n", "put BREAK"),
    ("  averyveryverylongname = 1\r\n  x = averyveryverylongname\r\n", "longer than 15"),
])
def test_linter(body, hit):
    out = as_lang.lint(HEAD + body + TAIL)
    if hit is None:
        assert out == []
    else:
        assert any(hit in x for x in out), out


def test_linter_wants_right_number_of_axes():
    assert any("values" in x for x in as_lang.lint(HEAD + "  LMOVE p\r\n" + TAIL, 3))


def test_manual_sample_program_reads_clean():
    """Single pass circular arc welding, arc manual appendix 1.2."""
    text = ("W1SET 1 = 33,250,27,3,2,0", "W2SET 1 = 1.3,170,22.5", "JMOVE #a0", "LWS a1", "C1WC a2, 1", "C1WC a3, 1",
            "C1WC a4, 1", "C2WE a1, 1, 1", "LDEPART 100")
    f = ".PROGRAM s()\r\n" + "".join(f"  {x}\r\n" for x in text) + ".END\r\n.TRANS\r\n"
    Tt = T_from_xyzoat([0, 35.9, 544.9, 90, 21.8, -90])
    for k, a in enumerate((0, 90, 180, 270), 1):
        f += f"a{k} {50 * np.cos(np.radians(a)):.3f} {1300 + 50 * np.sin(np.radians(a)):.3f} 100 0 180 0\r\n"
    f += ".END\r\n.JOINTS\r\n#a0 0 -20 -110 0 -50 0\r\n.END\r\n"
    assert as_lang.lint(f) == []
    from cad2as.robot import Arm
    vm = as_lang.VM(as_lang.parse(f), Arm(), Tt)
    assert vm.run("s") == "finished"
    P = np.array([s.T[:3, 3] for s in arcs(vm)[0]])
    assert np.abs(np.hypot(P[:, 0], P[:, 1] - 1300) - 50).max() < 0.01
    ang = np.unwrap(np.arctan2(P[:, 1] - 1300, P[:, 0]))
    assert abs(abs(ang[-1] - ang[0]) - 2 * np.pi) < 1e-3  # the full circle, once


# ---- other processes and shapes ------------------------------------------------------

def laser(**over):
    cell = Cell({"process": {"kind": "signal", "signal_on": 7, "signal_wait": 0.5, "signal_after": 0.4, **over}})
    return build(samples.t_joint(), lambda j: j.length > 200, cell)


def test_signal_process_for_a_laser_or_other_source():
    m, job, cell, plan, text = laser()
    body = text.replace("\r", "")
    assert "LWS" not in body and "W1SET" not in body
    assert body.count("SIGNAL 7\n") == 2 and body.count("    SIGNAL -7\n    TWAIT 0.4\n") == 2
    assert body.count("    IF f01.dry==0 THEN\n      SIGNAL 7\n      TWAIT 0.5\n    END\n") == 2
    # the source is on only between the two ends of a seam
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal"), vm.run("f01")
    assert len(arcs(vm)) == 2
    rep = verify.check(text, plan, m, cell)
    assert rep.ok, (rep.lint, rep.errors)
    assert rep.path_error < 0.01
    # it burns for the wait plus the seam, not while approaching or leaving
    for run in arcs(vm):
        assert abs(run[-1].t - run[0].t - (0.5 + 240 / (50 / 6))) < 0.1


def test_output_stays_off_in_the_proof_runs():
    m, job, cell, plan, text = laser()
    for name, on_seam in (("f01.prf", False), ("f01.off", True)):
        vm = verify.make_vm(text, job, cell)
        vm.run("f01.cal")
        assert vm.run(name) == "finished"
        assert 7 not in [x for _, x in vm.signals] and not any(s.arc for s in vm.samples)
        Tbp = J.place(job["setups"][0])
        P = (np.array([s.T[:3, 3] for s in vm.samples]) - Tbp[:3, 3]) @ Tbp[:3, :3]
        d = np.minimum(np.hypot(P[:, 1] - 70, P[:, 2] - 10), np.hypot(P[:, 1] - 80, P[:, 2] - 10))
        assert (d[(P[:, 0] > 40) & (P[:, 0] < 260)].min() < 0.01) == on_seam
        # a single weld started afterwards does not switch it on either
        assert vm.run("f01.w1") == "finished" and 7 not in [x for _, x in vm.signals]


def test_output_goes_off_when_the_program_stops():
    m, job, cell, plan, text = laser()
    body = text.replace("\r", "")
    init = body[body.index(".PROGRAM f01.init()"):]
    assert "  SIGNAL -7\n  RUNMASK 7,1\n" in init[:init.index(".END")]
    # stopped in the middle of a seam
    lines = text.split("\r\n")
    k = next(i for i, x in enumerate(lines) if x.strip() == "SIGNAL 7")
    for word in ("HALT", "PAUSE"):
        cut = "\r\n".join(lines[:k + 3] + ["  " + word] + lines[k + 3:])
        vm = verify.make_vm(cut, job, cell)
        vm.run("f01.cal")
        seen = []
        vm.on_pause = lambda v: seen.append(v.arc)
        end = vm.run("f01")
        if word == "HALT":
            assert "halted" in end and vm.signals[-1][1] == -7 and not vm.arc
        else:
            assert end == "finished" and seen == [False]
    # without RUNMASK it would have stayed on
    cut = "\r\n".join(lines[:k + 3] + ["  HALT"] + lines[k + 3:]).replace("  RUNMASK 7,1\r\n", "")
    vm = verify.make_vm(cut, job, cell)
    vm.run("f01.cal"), vm.run("f01")
    assert vm.signals[-1][1] == 7 and vm.arc


def test_steps_in_the_file_fit_the_process(tee):
    arc, sig = tee[4], laser()[4]
    path = build(samples.t_joint(), lambda j: j.length > 200, Cell({"process": {"kind": "path"}}))[4]
    assert "run f01 with WELD OFF, then weld" in arc and "f01.off" not in arc and "RUNMASK" not in arc
    assert "WELD OFF" not in sig and "run f01.off: on the seams, output 7 stays off" in sig
    assert "WELD ON/OFF on the pendant does not block an output" in sig
    assert "motion only" in path and "WELD OFF" not in path and "f01.off" not in path
    for text in (arc, sig, path):
        names = set(re.findall(r"^\.PROGRAM (\S+)\(", text, re.M))
        listed = ",".join(re.findall(r"^; DELETE/P (\S+)\r$", text, re.M)).split(",")
        assert set(listed) == names and len(listed) == len(names)


def test_path_only():
    cell = Cell({"process": {"kind": "path"}})
    m, job, cell, plan, text = build(samples.tube_on_plate(), lambda j: j.closed and abs(j.length - 188.5) < 0.1, cell)
    assert "SIGNAL" not in text and "C1MOVE" in text
    assert verify.check(text, plan, m, cell).ok


def test_round_the_corner_in_one_pass():
    parts = samples.t_joint()
    m = model(parts)
    js = [j for j in joints.find(m) if j.reachable and not j.one_body]
    longs = [j for j in js if j.length > 200]
    end = next(j for j in js if j.length < 20)
    job, cell = J.new_job(m), Cell()
    job["id"] = "f01"
    cell.data["schedules"][0]["travel"] = 0
    job["setups"][0]["ops"].append(J.weld_op(job, m, longs[0].refs + end.refs + longs[1].refs))
    plan = make_plan(job, m, cell)
    w = [w for k, w in plan.setups[0].items if k == "weld"]
    assert w and w[0].ok, [i.text for i in plan.issues]
    text, _ = as_writer.write(plan)
    assert len(re.findall(r"^    LWC ", text.replace("\r", ""), re.M)) == 5     # two blended corners
    rep = verify.check(text, plan, m, cell)
    assert rep.lint == [] and not [e for e in rep.errors if "overlaps" not in e], rep.errors
    assert rep.path_error < 0.05


def test_stitches_run_in_order_and_only_on_the_stitches():
    def edit(job, m):
        job["setups"][0]["ops"] = job["setups"][0]["ops"][:1]
        job["setups"][0]["ops"][0]["stitch"] = {"len": 40, "gap": 60}
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal"), vm.run("f01")
    runs = arcs(vm)
    T = J.place(job["setups"][0])
    spans = [sorted((((np.array([s.T[:3, 3] for s in r]) - T[:3, 3]) @ T[:3, :3])[:, 0][[0, -1]]).round(2)) for r in runs]
    assert [abs(b - a) for a, b in spans] == [40, 40, 40]
    assert verify.check(text, plan, m, cell).ok


def test_operator_lines_and_pause():
    def edit(job, m):
        ops = job["setups"][0]["ops"]
        ops.insert(1, {"type": "pause", "id": "h1", "name": "Pause", "on": True, "text": 'turn "it" over; go'})
        ops.insert(2, {"type": "as", "id": "a1", "name": "AS", "on": True, "lines": ["SIGNAL 5", ".END", "; 주석", "TWAIT 0.5"]})
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    assert as_lang.lint(text, 3, verify.taught_names(job)) == []
    assert "  SIGNAL 5\r\n" in text and text.count(".END") == text.count(".PROGRAM") + 1
    vm = verify.make_vm(text, job, cell)
    vm.run("f01.cal")
    assert vm.run("f01") == "finished" and (5 in [x for _, x in vm.signals])


def test_sensor_arm_is_lifted_first():
    cell = Cell({"process": {"sensor_signal": 12}})
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, cell)
    vm = verify.make_vm(text, job, cell)
    vm.on.add(12)                                   # the sensor is down
    vm.run("f01.cal")
    assert vm.signals == [(0.0, -12)] and 12 not in vm.on
    vm.signals.clear()
    n, t0 = len(vm.samples), vm.t
    vm.run("f01")
    assert [x for _, x in vm.signals] == [-12]      # once per run, not before every weld
    moved = next(s.t for s in vm.samples[n:] if s.kind in "JL")
    assert moved - t0 >= 1.5 - 1e-9
    # a single weld lifts it when it is down
    vm.on.add(12)
    vm.signals.clear()
    t0 = vm.t
    vm.run("f01.w1")
    assert [x for _, x in vm.signals] == [-12] and vm.signals[0][0] == t0


def reused(var, ext=None):
    def edit(job, m):
        job["setups"][0]["frame"].update(mode="reuse", var=var)
        if ext:
            job["setups"][0]["ext"] = {"mode": "set", "values": ext}
    return build(samples.t_joint(), lambda j: j.length > 200, edit=edit)


def test_frame_touched_for_another_job_needs_no_touching():
    m, job, cell, plan, text = reused("jobx.wf2")
    assert not [i.text for i in plan.errors]
    assert "POINT f01.wf1 = jobx.wf2" in text and "FRAME(" not in text and "HERE f01.o1" not in text
    assert "no touching, uses jobx.wf2" in text
    rep = verify.check(text, plan, m, cell)
    assert rep.ok, (rep.lint, rep.errors)
    # the track has to stand where jobx was touched
    vm = verify.make_vm(text, job, cell, ext=[500, 10, 20])
    assert vm.run("f01") == "finished" and len(arcs(vm)) == 2
    vm = verify.make_vm(text, job, cell, ext=[500, 10, 20])
    vm.ext = [503, 10, 20]
    assert "waiting at PAUSE in f01.chk1" in vm.run("f01") and not any(s.arc for s in vm.samples)
    assert any("run jobx.cal" in x for x in vm.output)
    # and jobx must have been touched
    vm = verify.make_vm(text, job, cell)
    vm.reals["jobx.sig2"] = 0
    assert "halted" in vm.run("f01") and "touch the corners of jobx" in vm.output[-1]
    vm = verify.make_vm(text, job, cell)
    del vm.reals["jobx.sig2"]
    with pytest.raises(as_lang.ASError, match="jobx.sig2 is not defined"):
        vm.run("f01")


def test_second_drawing_really_runs_on_the_frame_of_the_first():
    """Touch for job one, then run another part that sits in the same corner without touching."""
    m1, job1, cell, plan1, text1 = build(samples.t_joint(), lambda j: j.length > 200, jid="joba")
    m2, job2, _, plan2, text2 = build(samples.t_joint(), lambda j: j.length > 200, jid="jobb", edit=lambda job, m: (
        job["setups"][0]["frame"].update(mode="reuse", var="joba.wf1")))
    ext = [640.0, 33.0, -5.0]
    first = verify.make_vm(text1, job1, cell, ext=ext)
    assert first.run("joba.cal") == "finished"
    vm = as_lang.VM(as_lang.parse(text2), cell.arm, cell.T_tool, cell.n_ext, cell.home, ext)
    vm.trans["joba.wf1"] = first.trans["joba.wf1"]
    vm.reals.update({k: v for k, v in first.reals.items() if k.startswith(("joba.e1", "joba.sig1"))})
    assert vm.run("jobb") == "finished"
    first.run("joba")
    a, b = ([s.T[:3, 3] for s in run] for run in (arcs(first)[0], arcs(vm)[0]))
    assert np.allclose(a, b, atol=1e-6)


def test_frame_from_elsewhere():
    m, job, cell, plan, text = reused("fixa.frame")
    assert "POINT f01.wf1 = fixa.frame" in text and "fixa.e" not in text
    assert any("where the track and positioners stood" in i.text for i in plan.issues if i.level == "warn")
    assert verify.check(text, plan, m, cell).ok
    m, job, cell, plan, text = reused("fixa.frame", [1500, -45, 0])
    assert verify.check(text, plan, m, cell).ok
    vm = verify.make_vm(text, job, cell, ext=[200, 0, 0])
    vm.reals["f01.dry"] = 0
    assert "halted" in vm.run("f01.w1") and vm.output[-1] == "f01 STOP: JT7 is not at 1500, run f01"


@pytest.mark.parametrize("var,why", [("", "already taught"), ("9abc", "already taught"), ("f01.wf1", "itself"),
                                     ("jobx.wf1", None), ("f01.wf2", None), ("fixframe", None)])
def test_frame_variable_must_make_sense(var, why):
    def edit(job, m):
        job["setups"][0]["frame"].update(mode="reuse", var=var)
    if why:
        with pytest.raises(J.CadError, match=why):
            build(samples.t_joint(), lambda j: j.length > 200, edit=edit)
    else:
        assert not build(samples.t_joint(), lambda j: j.length > 200, edit=edit)[3].errors


def test_six_axis_robot_has_nothing_to_wait_for():
    cell = Cell({"robot": {"axes": 6}})
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, cell)
    assert "WHILE" not in text and "DEXT" not in text and ".e1" not in text


def test_weave_and_crater_options():
    cell = Cell()
    cell.data["schedules"][0].update(weave_mm=3, weave_hz=2, crater_s=0)
    m, job, cell, plan, text = build(samples.t_joint(), lambda j: j.length > 200, cell)
    body = text.replace("\r", "")
    assert "  W1SET 1 = 50,150,19.5,3,2,0\n" in body
    assert re.search(r"LWE f01.wf1\+f01.p1\[2\],1\n", body)    # no crater number when there is no crater time
