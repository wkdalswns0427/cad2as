"""Kinematics checked against numbers printed in the Kawasaki manuals."""
import numpy as np
import pytest

from cad2as.geom import (R_to_oat, T_from_xyzoat, frame_from_points, interp_T, oat_to_R,
                         rot_angle, rotvec, xyzoat_from_T, circle_through, arc_point)
from cad2as.robot import Arm

arm = Arm()


def wrist_point(q):
    return arm.fk_all(q)[5][:3, 3]


def test_drawn_pose_matches_drawing():
    # the drawing shows the arm with the forearm level: P at 165+1030 forward, 430+820+210 up
    assert np.allclose(wrist_point([0, 0, -90, 0, 0, 0]), [0, 1195, 1460], atol=1e-6)
    assert np.allclose(arm.fk([0, 0, -90, 0, 0, 0])[:3, 3], [0, 1310, 1460], atol=1e-6)


@pytest.mark.parametrize("what,expect", [("front", 2036.2), ("top", 2301.2), ("rear", 1706.2)])
def test_working_range_outer(what, expect):
    # arm stretched straight: JT3 = -delta puts the wrist in line with the upper arm
    j3 = -arm.delta
    if what == "front":
        got = wrist_point([0, 90, j3, 0, 0, 0])[1]
    elif what == "top":
        got = wrist_point([0, 0, j3, 0, 0, 0])[2]
    else:
        got = -wrist_point([0, -90, j3, 0, 0, 0])[1]
    assert abs(got - expect) < 0.1


def test_working_range_inner_radius():
    # JT3 = -175: P runs on a circle around JT2 whose front edge is drawn at 518.1
    p = wrist_point([0, 0, -175, 0, 0, 0]) - np.array([0, 165, 430])
    assert abs(165 + np.linalg.norm(p) - 518.1) < 0.1


def test_working_range_low_points():
    # lowest point of the front lobe (1331.3 below the mounting surface) and of the rear lobe (621.2)
    j2 = 150
    j3 = np.linspace(-175, 90, 20001)
    z = [wrist_point([0, j2, a, 0, 0, 0])[2] for a in j3[::40]]
    assert abs(min(z) + 1331.3) < 0.5
    z = [wrist_point([0, -90, a, 0, 0, 0])[2] for a in j3[::40]]
    assert abs(min(z) + 621.2) < 0.5


def test_where_example_in_as_manual():
    # AS manual 5-55: JT1 = 9.999, others 0 -> X 15.627 Y 88.633, O -9.999 A 0 T 0
    r = 90.0
    T = arm.fk([9.999, 0, 0, 0, 0, 0])
    o, a, t = R_to_oat(T[:3, :3])
    assert (round(o, 3), round(a, 3), round(t, 3)) == (-9.999, 0.0, 0.0)
    direction = T[:2, 3] / (165 - 210)  # radius of this arm at zero is 165 - 210
    assert np.allclose(direction * r, [15.627, 88.633], atol=2e-3)


def test_hoisting_posture_points_flange_down():
    T = arm.fk([0, -85, -175, 0, -90, 0])
    assert np.allclose(T[:3, 2], [0, 0, -1], atol=1e-9)
    assert T[1, 3] > 0  # forearm folded forward, as drawn


def test_ik_round_trip_random():
    rng = np.random.default_rng(1)
    n = 4000
    Q = rng.uniform(arm._lo, arm._hi, (n, 6))
    Q[:, 4] = np.where(np.abs(Q[:, 4]) < 2, 5.0, Q[:, 4])
    T = arm.fk_batch(Q)
    for i in range(0, n, 200):
        assert np.allclose(T[i], arm.fk(Q[i]), atol=1e-9)
    hit = np.zeros(n, bool)
    for front in (True, False):
        for up in (True, False):
            for w in (1, -1):
                S, ok = arm.ik_batch(T, wrist=w, front=front, elbow_up=up)
                back = arm.fk_batch(S)
                good = ok & (np.abs(back - T).max(axis=(1, 2)) < 1e-6)
                assert good[ok].all()  # every reported solution really reaches the pose
                d = (S - Q + 180) % 360 - 180
                hit |= good & (np.abs(d).max(axis=1) < 1e-4)
    assert hit.all()  # and the original joints are always among the solutions


def test_wrist_singularity_is_finite():
    T = arm.fk([10, 5, -80, 30, 0, 40])
    Q, ok = arm.ik_batch(T, wrist=-1)
    assert ok[0] and np.allclose(arm.fk(Q[0]), T, atol=1e-6)


def test_oat_round_trip_and_special_cases():
    rng = np.random.default_rng(2)
    for _ in range(500):
        v = rng.uniform([-180, 0, -180], [180, 180, 180])
        R = oat_to_R(*v)
        assert np.allclose(oat_to_R(*R_to_oat(R)), R, atol=1e-9)
    for v in [(30, 0, 40), (30, 180, 40), (0, 180, 0), (0, 0, 0)]:
        R = oat_to_R(*v)
        assert np.allclose(oat_to_R(*R_to_oat(R)), R, atol=1e-9)


def test_oat_matches_manual_tool_example():
    # arc manual 12-3: torch tool 0,0,404,90,55,-90 tilts the wire towards flange +Y
    R = T_from_xyzoat([0, 0, 404, 90, 55, -90])[:3, :3]
    assert np.allclose(R[:, 2], [0, np.sin(np.radians(55)), np.cos(np.radians(55))], atol=1e-9)
    assert np.allclose(R[:, 0], [1, 0, 0], atol=1e-9)


def test_frame_function():
    F = frame_from_points([10, 20, 30], [110, 20, 30], [40, 70, 30], [10, 20, 30])
    assert np.allclose(F[:3, :3], np.eye(3)) and np.allclose(F[:3, 3], [10, 20, 30])
    with pytest.raises(ValueError):
        frame_from_points([0, 0, 0], [1, 0, 0], [2, 0, 0], [0, 0, 0])


def test_interp_and_rotvec():
    A, B = T_from_xyzoat([0, 0, 0, 10, 20, 30]), T_from_xyzoat([10, 0, 0, 50, 70, -20])
    assert np.allclose(interp_T(A, B, 0), A) and np.allclose(interp_T(A, B, 1), B, atol=1e-9)
    m = interp_T(A, B, 0.5)
    assert abs(rot_angle(A[:3, :3], m[:3, :3]) - rot_angle(m[:3, :3], B[:3, :3])) < 1e-6
    R = oat_to_R(0, 180, 0)
    assert abs(np.linalg.norm(rotvec(R)) - np.pi) < 1e-9


def test_arc():
    c, n, sweep = circle_through([10, 0, 0], [0, 10, 0], [-10, 0, 0])
    assert np.allclose(c, 0) and abs(sweep - 180) < 1e-9
    assert np.allclose(arc_point([10, 0, 0], c, n, 90), [0, 10, 0])
    _, _, sweep = circle_through([10, 0, 0], [-10, 0, 0], [0, -10, 0])
    assert abs(sweep - 270) < 1e-9


def test_xyzoat_round_trip():
    v = [100, 200, 300, 10, 15, 30]
    assert np.allclose(xyzoat_from_T(T_from_xyzoat(v)), v)
