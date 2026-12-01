import numpy as np

from cad2as.cell import Cell
from cad2as import as_writer, job as J, joints, verify
from cad2as.collide import Torch, Work, against, point_tri_dist, subdivide, torch_turn
from cad2as.plan import make_plan, near
from cad2as.geom import T_inv, T_make
from shapes import model, samples


def test_point_triangle_distance_against_brute_force():
    rng = np.random.default_rng(3)
    T = rng.uniform(-1, 1, (300, 3, 3))
    P = rng.uniform(-2, 2, (300, 3))
    d = point_tri_dist(P, T)
    g = np.linspace(0, 1, 60)
    u, v = np.meshgrid(g, g)
    keep = u + v <= 1
    u, v = u[keep], v[keep]
    for i in range(300):
        pts = T[i, 0] + u[:, None] * (T[i, 1] - T[i, 0]) + v[:, None] * (T[i, 2] - T[i, 0])
        brute = np.linalg.norm(pts - P[i], axis=1).min()
        assert d[i] <= brute + 1e-9 and brute - d[i] < 0.06


def test_subdivide_keeps_area():
    T = np.array([[[0, 0, 0], [3000, 0, 0], [0, 50, 0]]], float)
    S = subdivide(T, 40)
    area = np.linalg.norm(np.cross(S[:, 1] - S[:, 0], S[:, 2] - S[:, 0]), axis=1).sum() / 2
    assert abs(area - 75000) < 1e-3
    e = np.linalg.norm(S - np.roll(S, 1, axis=1), axis=2)
    assert e.max() <= 40 + 1e-9


def test_work_distance():
    m = model([("Box", samples.box(0, 0, 0, 1000, 500, 20))])
    w = Work(m.triangles())
    d = w.distance([[500, 250, 30], [500, 250, 500], [-5, 250, 10]], 60)
    assert abs(d[0] - 10) < 1e-6 and np.isinf(d[1]) and abs(d[2] - 5) < 1e-6


def test_nozzle_in_a_fillet_clears_but_not_when_tilted():
    cell = Cell()
    tor = Torch(cell)
    m = model(samples.t_joint())
    w = Work(m.triangles())

    def pose(wire):
        z = np.array(wire, float) / np.linalg.norm(wire)
        x = np.array([1.0, 0, 0])
        R = np.column_stack([x, np.cross(z, x), z])
        # flange pose that puts the wire tip on the root (150, 70, 10)
        return T_make(R, [150, 70, 10]) @ T_inv(cell.T_tool)

    gap, who = tor.check(w, np.eye(4), pose([0, 1, -1])[None])
    assert gap[0] > 1.0  # 45 deg: rim clears both plates
    expect = 15 * np.sqrt(0.5) - 11 * np.sqrt(0.5)
    assert abs(gap[0] - expect) < 1.0
    gap, who = tor.check(w, np.eye(4), pose([0, 1, -0.15])[None])
    assert gap[0] < 0 and who[0] == "Nozzle"


def test_arm_spheres_are_used():
    cell = Cell()
    tor = Torch(cell)
    arm = cell.arm
    q = np.array([[0, 0, -90, 0, -60, 0]], float)
    links = arm.fk_links_batch(q)
    # a post standing right under the forearm
    m = model([("Post", samples.box(-30, 600, 900, 60, 60, 500))])
    gap, who = tor.check(Work(m.triangles()), np.eye(4), links[-1], links)
    assert gap[0] < 0 and who[0] == "Forearm"


# ---- the torch against the robot's own arm (90202-1144DEB, 9.1) ---------------------------------

def own(cell, *Q):
    L = cell.arm.fk_links_batch(np.array(Q, float))
    return Torch(cell).own_gap(L[-1], L)


def test_torch_body_meets_the_forearm_when_the_wrist_folds_back():
    cell = Cell()
    gap, who = own(cell, [0, 20, -80, 0, -90, 0], [0, 20, -80, 0, -120, 0], [0, 20, -80, 0, -134, 0], [0, 20, -80, 0, 134, 170])
    assert np.isinf(gap[0]) and np.isinf(gap[1])
    assert gap[2] < -3 and gap[3] < -3 and who[2] == "Torch body > forearm"
    assert against(who[2]) == ("Torch body", "the robot's forearm") and against("Nozzle") == ("Nozzle", "the work")
    assert near(who[2], -4.2) == "Torch body overlaps the robot's forearm by 4.2 mm"
    assert near("Nozzle", 0.4) == "Nozzle comes within 0.4 mm of the work"


def test_own_gap_against_brute_force():
    rng = np.random.default_rng(5)
    cell = Cell({"torch": {"sensor": {"on": True}}})
    T = Torch(cell)
    n = 1000
    Q = np.column_stack([rng.uniform(-160, 160, n), rng.uniform(-80, 140, n), rng.uniform(-170, 80, n),
                         rng.uniform(-170, 170, n), rng.uniform(-132, 132, n), rng.uniform(-180, 180, n)])
    L = cell.arm.fk_links_batch(Q)
    gap, who = T.own_gap(L[-1], L)
    X = np.einsum("nij,kj->nki", L[-1][:, :3, :3], T.C) + L[-1][:, None, :3, 3]
    best = np.full(len(Q), np.inf)
    for j, a, b, r, _ in T.own:
        a, b = np.array(a, float), np.array(b, float)
        P = np.einsum("nji,nkj->nki", L[j][:, :3, :3], X - L[j][:, None, :3, 3])
        s = np.clip(((P - a) @ (b - a)) / ((b - a) @ (b - a)), 0, 1)
        best = np.minimum(best, (np.linalg.norm(P - a - s[..., None] * (b - a), axis=2) - r - T.R).min(1))
    small = best < T.clear + 3.0
    assert small.sum() > 40 and (~small).sum() > 40
    assert np.allclose(gap[small], best[small], atol=1e-9) and np.isinf(gap[~small]).all()


def test_sensor_electronics_limit_the_wrist():
    """The shelf sits opposite the neck; folded towards it the wrist has less room."""
    plain, fitted = Cell(), Cell({"torch": {"sensor": {"on": True}}})
    q = lambda j5, j6: [0, 20, -80, 0, j5, j6]
    free = lambda c, j6: min(a for a in range(60, 135) if not np.isinf(own(c, q(-a, j6))[0][0]))
    worst = min(free(fitted, j6) for j6 in range(0, 360, 15))
    assert worst < free(plain, 0) - 5


def test_planner_keeps_the_torch_off_the_forearm():
    """The window frame example once folded JT5 to -130 in a corner weld."""
    m = model(samples.window_frame())
    cell = Cell()
    job = J.new_job(m)
    job["id"] = "fr"
    for j in joints.find(m):
        if j.reachable and not j.one_body and j.kind == "Fillet" and j.length < 60:
            job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
    plan = make_plan(job, m, cell)
    text, _ = as_writer.write(plan)
    rep = verify.check(text, plan, m, cell)
    assert rep.samples and not [e for e in rep.errors if "forearm" in e]
    if not plan.errors:
        L = cell.arm.fk_links_batch(np.array([s.q for s in rep.samples]))
        assert Torch(cell).own_gap(L[-1], L)[0].min() >= -0.2


def test_bodies_follow_the_way_the_torch_is_turned_on_the_flange():
    a = Cell()
    b = Cell({"tool": {"xyzoat": [35.9, 0, 544.9, 0, 21.8, 0]}})     # same torch, turned so that the neck bends to +X
    assert abs(torch_turn(a)) < 1e-9 and abs(torch_turn(b) + 90) < 1e-9
    Ta, Tb = Torch(Cell({"torch": {"sensor": {"on": True}}})), Torch(Cell({"tool": b["tool"], "torch": {"sensor": {"on": True}}}))
    turned = np.column_stack([Ta.C[:, 1], -Ta.C[:, 0], Ta.C[:, 2]])
    body = np.array([n not in ("Nozzle",) for n in Ta.N])
    assert np.allclose(turned[body], Tb.C[body], atol=1e-9)
    # a straight torch has no direction to follow
    assert torch_turn(Cell({"tool": {"xyzoat": [0, 0, 400, 0, 0, 0]}})) == 0


def test_narrower_controller_limits_are_kept():
    m = model(samples.t_joint())
    js = [j for j in joints.find(m) if j.reachable and not j.one_body and j.length > 200]

    def plan(**lim):
        cell = Cell({"robot": {"limits": lim}}) if lim else Cell()
        job = J.new_job(m)
        for j in js:
            job["setups"][0]["ops"].append(J.weld_op(job, m, j.refs, j.bis))
        return cell, make_plan(job, m, cell)

    cell, p = plan()
    Q = np.concatenate([w.Q for k, w in p.setups[0].items if k == "weld"])
    assert np.abs(Q[:, 3]).max() > 8
    cell, p = plan(lo=[-165, -90, -175, -10, -135, -200], hi=[165, 150, 90, 10, 135, 200])
    for k, w in p.setups[0].items:
        if k == "weld" and w.ok:
            assert np.abs(w.Q[:, 3]).max() <= 10 - 3 + 1e-6
    assert Cell({"robot": {"limits": {"hi": [165, 150, 90, 180, 135, 400]}}}).problems()
    assert Cell({"robot": {"limits": {"lo": [0, -90, -175, -180, 140, -360]}}}).problems()
    assert not Cell().problems()
