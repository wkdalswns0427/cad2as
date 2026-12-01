"""Vectors, rotations and Kawasaki pose conversions.

Kawasaki poses are X Y Z O A T.  O, A, T are Euler angles applied as
rotate O about Z, then A about the new Y, then T about the new Z
(AS Language Reference Manual 90209-1022, Appendix 3), so R = Rz(O) Ry(A) Rz(T).
All lengths are millimetres, all angles are degrees.
"""

from __future__ import annotations

import numpy as np

EPS = 1e-9


def unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < EPS:
        raise ValueError("zero-length vector")
    return v / n


def any_perp(v) -> np.ndarray:
    """Some unit vector perpendicular to v."""
    v = unit(v)
    a = np.array([1.0, 0, 0]) if abs(v[0]) < 0.8 else np.array([0, 1.0, 0])
    return unit(np.cross(v, a))


def rotx(deg: float) -> np.ndarray:
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def roty(deg: float) -> np.ndarray:
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotz(deg: float) -> np.ndarray:
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_axis(axis, deg: float) -> np.ndarray:
    """Rotation matrix about an arbitrary axis (Rodrigues)."""
    x, y, z = unit(axis)
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    C = 1 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def wrap180(a):
    """Wrap degrees into (-180, 180]."""
    return -((-np.asarray(a, float) + 180.0) % 360.0 - 180.0)


def oat_to_R(o: float, a: float, t: float) -> np.ndarray:
    return rotz(o) @ roty(a) @ rotz(t)


def R_to_oat(R) -> tuple[float, float, float]:
    R = np.asarray(R, float)
    a = np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0)))
    if np.hypot(R[0, 2], R[1, 2]) > 1e-7:
        o = np.degrees(np.arctan2(R[1, 2], R[0, 2]))
        t = np.degrees(np.arctan2(R[2, 1], -R[2, 0]))
    elif R[2, 2] > 0:  # A = 0: only O + T matters
        o, t, a = np.degrees(np.arctan2(R[1, 0], R[0, 0])), 0.0, 0.0
    else:  # A = 180: only O - T matters
        o, t, a = np.degrees(np.arctan2(-R[1, 0], -R[0, 0])), 0.0, 180.0
    return float(wrap180(o)), float(a), float(wrap180(t))


def T_make(R, p) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def T_inv(T) -> np.ndarray:
    R, p = T[:3, :3], T[:3, 3]
    return T_make(R.T, -R.T @ p)


def T_from_xyzoat(v) -> np.ndarray:
    v = [float(x) for x in v]
    return T_make(oat_to_R(*v[3:6]), v[:3])


def xyzoat_from_T(T) -> list[float]:
    return [float(x) for x in T[:3, 3]] + list(R_to_oat(T[:3, :3]))


def frame_from_points(p1, p2, p3, p4) -> np.ndarray:
    """Same as AS FRAME(p1, p2, p3, p4).

    X runs from p1 to p2, p3 lies in the XY plane on the +Y side, the origin is p4.
    """
    p1, p2, p3, p4 = (np.asarray(p, float) for p in (p1, p2, p3, p4))
    x = unit(p2 - p1)
    v = p3 - p1
    z = np.cross(x, v)
    if np.linalg.norm(z) < 1e-6 * max(1.0, np.linalg.norm(v)):
        raise ValueError("the three reference points are in one line")
    z = unit(z)
    return T_make(np.column_stack([x, np.cross(z, x), z]), p4)


def rot_angle(Ra, Rb) -> float:
    """Angle in degrees between two orientations."""
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def rotvec(R) -> np.ndarray:
    """Rotation matrix to rotation vector (radians)."""
    ang = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if ang < 1e-9:
        return np.zeros(3)
    if np.pi - ang < 1e-5:  # near 180 deg: take the axis from the symmetric part
        B = (R + np.eye(3)) / 2
        k = int(np.argmax(np.diag(B)))
        return unit(B[:, k]) * ang
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * ang / (2 * np.sin(ang))


def interp_T(Ta, Tb, s: float) -> np.ndarray:
    """Straight-line position, constant-rate rotation (what LMOVE does)."""
    w = rotvec(Ta[:3, :3].T @ Tb[:3, :3])
    n = np.linalg.norm(w)
    R = Ta[:3, :3] @ rot_axis(w / n, np.degrees(n) * s) if n > 1e-9 else Ta[:3, :3]
    return T_make(R, Ta[:3, 3] * (1 - s) + Tb[:3, 3] * s)


def circle_through(p0, p1, p2):
    """Centre, unit normal and signed sweep (deg) of the arc p0 -> p1 -> p2."""
    p0, p1, p2 = (np.asarray(p, float) for p in (p0, p1, p2))
    a, b = p1 - p0, p2 - p0
    n = np.cross(a, b)
    n2 = float(n @ n)
    if n2 < 1e-12:
        raise ValueError("arc points are in one line")
    c = p0 + (np.cross(n, a) * (b @ b) + np.cross(b, n) * (a @ a)) / (2 * n2)
    n = n / np.sqrt(n2)
    u = unit(p0 - c)
    v = np.cross(n, u)
    ang = lambda p: np.degrees(np.arctan2((p - c) @ v, (p - c) @ u)) % 360.0
    return c, n, ang(p2)


def arc_point(p0, c, n, deg: float) -> np.ndarray:
    return c + rot_axis(n, deg) @ (np.asarray(p0, float) - c)
