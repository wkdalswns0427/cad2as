"""Kinematics of the Kawasaki BA006L.

Dimensions come from the BA006L drawing (90202-1144DEB section 3.2 and 90151-0369DEA).
Joint signs and the zero pose follow Kawasaki's convention:

* JT1 = 0 faces base +Y and +JT1 turns clockwise seen from above (towards +X).
* All joints zero: upper arm and forearm both straight up, flange frame parallel to base.
* +JT2 leans forward, +JT3 raises the forearm backwards, JT5 = -90 with the forearm
  level points the flange straight down.

The tests check this against the working-range envelope in the drawing, the WHERE
example in the AS manual and the hoisting posture figure.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .geom import T_make, rotx, rotz, wrap180

RAD = np.pi / 180.0


@dataclass
class Arm:
    name: str = "BA006L"
    d1: float = 430.0   # mounting surface to JT2
    a1: float = 165.0   # JT1 axis to JT2
    a2: float = 820.0   # JT2 to JT3
    a3: float = 210.0   # JT3 to forearm axis
    d4: float = 1030.0  # JT3 to wrist centre along the forearm
    d6: float = 115.0   # wrist centre to flange
    lo: tuple = (-165.0, -90.0, -175.0, -180.0, -135.0, -360.0)
    hi: tuple = (165.0, 150.0, 90.0, 180.0, 135.0, 360.0)
    vmax: tuple = (210.0, 210.0, 220.0, 430.0, 430.0, 650.0)
    # Height of the AS base origin above the mounting surface (0, or d1 if the
    # controller uses the JT2 height).  Check it with the WHERE test in the app.
    base_z0: float = 0.0
    _lo: np.ndarray = field(init=False, repr=False)
    _hi: np.ndarray = field(init=False, repr=False)

    def __post_init__(self):
        self._lo = np.array(self.lo)
        self._hi = np.array(self.hi)
        self.L = float(np.hypot(self.d4, self.a3))
        self.delta = float(np.degrees(np.arctan2(self.a3, self.d4)))

    # ---- forward -------------------------------------------------------
    def fk_all(self, q) -> list[np.ndarray]:
        """Transforms of base, JT1..JT6 link frames and the flange, in AS base coordinates."""
        q = np.asarray(q, float)
        t = lambda x, y, z: T_make(np.eye(3), (x, y, z))
        r = lambda R: T_make(R, (0, 0, 0))
        T0 = t(0, 0, -self.base_z0)
        T1 = T0 @ r(rotz(-q[0]))
        T2 = T1 @ t(0, self.a1, self.d1) @ r(rotx(-q[1]))
        T3 = T2 @ t(0, 0, self.a2) @ r(rotx(q[2]))
        T4 = T3 @ t(0, -self.a3, 0) @ r(rotz(q[3]))
        T5 = T4 @ t(0, 0, self.d4) @ r(rotx(q[4]))
        T6 = T5 @ t(0, 0, self.d6) @ r(rotz(q[5]))
        return [T0, T1, T2, T3, T4, T5, T6]

    def fk(self, q) -> np.ndarray:
        return self.fk_all(q)[-1]

    def fk_batch(self, Q) -> np.ndarray:
        """Flange transforms for an (N, 6) joint array."""
        return self.fk_links_batch(Q)[-1]

    def fk_links_batch(self, Q) -> list[np.ndarray]:
        """fk_all for many poses: seven (N, 4, 4) arrays."""
        Q = np.atleast_2d(np.asarray(Q, float))
        n = len(Q)

        def rz(d):
            c, s = np.cos(d * RAD), np.sin(d * RAD)
            M = np.zeros((n, 4, 4))
            M[:, 0, 0], M[:, 0, 1], M[:, 1, 0], M[:, 1, 1] = c, -s, s, c
            M[:, 2, 2] = M[:, 3, 3] = 1
            return M

        def rx(d):
            c, s = np.cos(d * RAD), np.sin(d * RAD)
            M = np.zeros((n, 4, 4))
            M[:, 1, 1], M[:, 1, 2], M[:, 2, 1], M[:, 2, 2] = c, -s, s, c
            M[:, 0, 0] = M[:, 3, 3] = 1
            return M

        t = lambda x, y, z: T_make(np.eye(3), (x, y, z))
        T0 = np.broadcast_to(t(0, 0, -self.base_z0), (n, 4, 4))
        T1 = T0 @ rz(-Q[:, 0])
        T2 = T1 @ t(0, self.a1, self.d1) @ rx(-Q[:, 1])
        T3 = T2 @ t(0, 0, self.a2) @ rx(Q[:, 2])
        T4 = T3 @ t(0, -self.a3, 0) @ rz(Q[:, 3])
        T5 = T4 @ t(0, 0, self.d4) @ rx(Q[:, 4])
        T6 = T5 @ t(0, 0, self.d6) @ rz(Q[:, 5])
        return [T0, T1, T2, T3, T4, T5, T6]

    # ---- inverse -------------------------------------------------------
    def ik_batch(self, T, wrist: int = -1, front: bool = True, elbow_up: bool = True):
        """Closed-form IK of flange poses T (N, 4, 4).

        wrist +1 is UWRIST (JT5 > 0), -1 is DWRIST (JT5 < 0).
        Returns (Q, reach) where reach is False when the wrist centre is out of range.
        JT4 and JT6 come back in (-180, 180]; joint limits are not applied here.
        """
        T = np.asarray(T, float)
        if T.ndim == 2:
            T = T[None]
        R, p = T[:, :3, :3], T[:, :3, 3].copy()
        p[:, 2] += self.base_z0
        w = p - self.d6 * R[:, :, 2]
        q1 = np.arctan2(w[:, 0], w[:, 1])
        if not front:
            q1 = q1 + np.pi
        u = w[:, 0] * np.sin(q1) + w[:, 1] * np.cos(q1) - self.a1
        v = w[:, 2] - self.d1
        c = (u * u + v * v - self.a2 ** 2 - self.L ** 2) / (2 * self.a2 * self.L)
        reach = np.abs(c) <= 1.0
        g = np.arccos(np.clip(c, -1, 1)) * (1 if elbow_up else -1)
        q2 = np.arctan2(u, v) - np.arctan2(self.L * np.sin(g), self.a2 + self.L * np.cos(g))
        q3 = -g - self.delta * RAD
        # wrist: R36 = (Rz(-q1) Rx(q3 - q2))^T R = Rz(q4) Rx(q5) Rz(q6)
        phi = q3 - q2
        c1, s1, cp, sp = np.cos(q1), np.sin(q1), np.cos(phi), np.sin(phi)
        z = np.zeros_like(q1)
        # rows of Rz(-q1) are [c1 s1 0; -s1 c1 0; 0 0 1]
        R03 = np.empty((len(T), 3, 3))
        R03[:, 0] = np.stack([c1, s1 * cp, -s1 * sp], -1)
        R03[:, 1] = np.stack([-s1, c1 * cp, -c1 * sp], -1)
        R03[:, 2] = np.stack([z, sp, cp], -1)
        M = np.swapaxes(R03, 1, 2) @ R
        q5 = np.arccos(np.clip(M[:, 2, 2], -1, 1)) * wrist
        s = float(wrist)
        q4 = np.arctan2(s * M[:, 0, 2], -s * M[:, 1, 2])
        q6 = np.arctan2(s * M[:, 2, 0], s * M[:, 2, 1])
        sing = np.abs(np.sin(q5)) < 1e-7  # JT4 and JT6 in line: put it all on JT6
        if np.any(sing):
            q4 = np.where(sing, 0.0, q4)
            flat = np.arctan2(M[:, 1, 0], M[:, 0, 0])
            q6 = np.where(sing, flat, q6)
        Q = np.stack([q1, q2, q3, q4, q5, q6], -1) / RAD
        Q[:, 0] = wrap180(Q[:, 0])
        Q[:, 3] = wrap180(Q[:, 3])
        Q[:, 5] = wrap180(Q[:, 5])
        # JT2 comes out of two arctan2: bring it into its own range
        Q[:, 1] = wrap180(Q[:, 1])
        return Q, reach

    def within(self, Q, margin: float = 0.0):
        Q = np.atleast_2d(Q)
        return np.all((Q >= self._lo + margin) & (Q <= self._hi - margin), axis=1)

    def margins(self, Q):
        """Distance in degrees of each joint to its nearest limit."""
        Q = np.atleast_2d(Q)
        return np.minimum(Q - self._lo, self._hi - Q)

    def unwrap(self, Q, seed=None):
        """Make JT4 and JT6 continuous along a path.

        With a seed the first pose takes the turn nearest to it, which is what the controller
        does on a joint move to a transformation.  The rest of the path follows from there,
        so a path that would run a joint into its limit later returns None.
        """
        Q = np.array(Q, float)
        for j in (3, 5):
            col = np.degrees(np.unwrap(np.radians(Q[:, j])))
            lo, hi = self._lo[j] - 1e-9, self._hi[j] + 1e-9
            turns = [col + 360.0 * k for k in (-2, -1, 0, 1, 2)]
            if seed is not None:
                turns = [c for c in turns if lo <= c[0] <= hi]
                turns = sorted(turns, key=lambda c: abs(c[0] - seed[j]))[:1]
            else:
                turns = sorted(turns, key=lambda c: abs(c[0]))
            turns = [c for c in turns if c.min() >= lo and c.max() <= hi]
            if not turns:
                return None
            Q[:, j] = turns[0]
        return Q

    def solve(self, T, seed=None, wrist=None, margin: float = 0.0):
        """Single-pose IK, front/elbow-up.  Returns joints or None."""
        best = None
        for w in ((wrist,) if wrist else (-1, 1)):
            Q, ok = self.ik_batch(T, wrist=w)
            if not ok[0]:
                continue
            Qu = self.unwrap(Q, seed)
            if Qu is None or not self.within(Qu, margin)[0]:
                continue
            q = Qu[0]
            cost = np.abs(q - seed).max() if seed is not None else np.abs(q[3]) + 0.2 * np.abs(q[5])
            if best is None or cost < best[0]:
                best = (cost, q)
        return None if best is None else best[1]
