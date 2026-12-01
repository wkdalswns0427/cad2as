"""Cell settings: robot, torch, motion and weld schedules (stored in cell.json)."""

from __future__ import annotations

import copy
import json
import os

import numpy as np

from .geom import T_from_xyzoat
from .robot import Arm

# The torch numbers below were read from the "REF Torch" body in
# Sensor_Retract_Arm_v4_assembly.step (95 mm body, 30 mm pipe, 21.8 deg neck, wire tip
# 544.9 mm from the top of the body and 35.9 mm off axis).  How the torch is turned on the
# flange is an assumption, so tool.confirmed stays False until the controller's own TOOL
# values have been typed in.
DEFAULTS = {
    "robot": {
        "model": "BA006L",
        "axes": 9,                  # joints the controller reports (monitor command ID)
        "base_z0": 0.0,             # AS base origin above the mounting surface: 0 or 430
        "floor_z": None,            # base Z of the floor or table under the work, None = not checked
        "model_checked": False,     # WHERE test passed
        "home": [0, -20, -110, 0, -50, 0],
        # motion range of the BA006L (90202-1144DEB, 3.2); enter the controller's own ULIMIT / LLIMIT when they are narrower
        "limits": {"lo": [-165, -90, -175, -180, -135, -360], "hi": [165, 150, 90, 180, 135, 360], "confirmed": False},
        "limit_margin": 3.0,
        "wrist_min": 8.0,           # smallest |JT5| allowed on a weld
    },
    "ext": [
        {"jt": 7, "name": "Track", "unit": "mm"},
        {"jt": 8, "name": "Positioner A", "unit": "deg"},
        {"jt": 9, "name": "Positioner B", "unit": "deg"},
    ],
    "tool": {"xyzoat": [0.0, 35.9, 544.9, 90.0, 21.8, -90.0], "confirmed": False, "tol": 3.0},
    "torch": {
        "stickout": 15.0,
        "nozzle_r": 11.0,
        "nozzle_len": 55.0,
        "clearance": 1.0,           # smallest gap allowed between torch and work, mm
        "max_tilt": 20.0,           # how far the planner may lean the torch by itself, deg
        "body": [                   # cylinders in flange coordinates
            {"name": "Torch body", "a": [0, 0, 0], "b": [0, 0, 120], "r": 47.5, "on": True},
            {"name": "Torch pipe", "a": [0, 0, 120], "b": [0, 0, 455], "r": 15, "on": True},
            {"name": "Torch neck", "a": [0, 0, 455], "b": [0, 13, 487], "r": 14, "on": True},
        ],
        # Gocator on its arm, lifted as while welding.  Cylinders around the parts of
        # Sensor_Retract_Arm_v4_assembly.step with the v5 and v6 clamps; y points to the sensor.
        "sensor": {"on": False, "parts": [
            {"name": "Sensor", "a": [0, 99, 389], "b": [0, 164, 210], "r": 27},
            {"name": "Sensor", "a": [0, 121, 397], "b": [0, 185, 218], "r": 27},
            {"name": "Sensor", "a": [0, 141, 405], "b": [0, 206, 225], "r": 27},
            {"name": "Sensor", "a": [0, 162, 412], "b": [0, 227, 233], "r": 27},
            {"name": "Sensor", "a": [0, 184, 420], "b": [0, 248, 240], "r": 27},
            {"name": "Sensor plate", "a": [20, 32, 358], "b": [20, 136, 327], "r": 27},
            {"name": "Sensor backplate", "a": [0, 80, 82], "b": [0, 80, 392], "r": 46},
            {"name": "Sensor clamp", "a": [-87, -63, 95], "b": [87, -63, 95], "r": 32},
            {"name": "Sensor clamp", "a": [-87, 63, 95], "b": [87, 63, 95], "r": 32},
            {"name": "Sensor clamp", "a": [-87, 102, 95], "b": [87, 102, 95], "r": 32},
            {"name": "Sensor clamp", "a": [-60, -84, 95], "b": [-60, 84, 95], "r": 26},
            {"name": "Sensor clamp", "a": [60, -84, 95], "b": [60, 84, 95], "r": 26},
            {"name": "Sensor lower clamp", "a": [-46, -20, 311], "b": [46, -20, 311], "r": 20},
            {"name": "Sensor lower clamp", "a": [-46, 20, 311], "b": [46, 20, 311], "r": 20},
            {"name": "Sensor lower clamp", "a": [-49, 56, 311], "b": [49, 56, 311], "r": 23},
            {"name": "Sensor electronics", "a": [-49, -76, 79], "b": [113, -76, 79], "r": 27},
            {"name": "Sensor electronics", "a": [-49, -106, 79], "b": [113, -106, 79], "r": 27},
            {"name": "Sensor electronics", "a": [-49, -135, 79], "b": [113, -135, 79], "r": 27},
        ]},
        "arm": True,                # also keep the forearm and wrist clear of the work
        "own": True,                # and the torch clear of the robot's own arm (90202-1144DEB, 9.1)
    },
    "motion": {
        "joint_pct": 20.0,          # air moves, % of max joint speed
        "air_mm_s": 250.0,
        "approach_mm_s": 100.0,
        "approach": 80.0,           # distance from the seam along the torch, mm
        "near": 10.0,
        "retract": 80.0,
        "air_accuracy": 10.0,
        "proof_offset": 10.0,       # stand-off of the proof run, mm
        "corner_blend": 6.0,
    },
    "process": {
        "kind": "arc",              # arc: LWS/LWC/LWE   signal: LMOVE + output   path: motion only
        "circular": True,
        "crater": True,
        "arc_at_start": "pendant",  # pendant: WELD ON/OFF key decides   off: program switches ARC OFF
        "signal_on": 1,
        "signal_wait": 0.4,         # stand still after switching the output on
        "signal_after": 0.3,        # and after switching it off
        "sensor_signal": 0,         # output that lowers the sensor arm (0 = not used)
        "frame_tol": 3.0,           # allowed mismatch of the taught points, mm
    },
    "schedules": [
        {"no": 1, "name": "Fillet, 3 mm wall", "speed": 50, "amps": 150, "volts": 19.5, "weave_mm": 0, "weave_hz": 0,
         "crater_s": 0.4, "crater_a": 110, "crater_v": 17.5, "work": 0, "travel": 8, "qualified": False},
        {"no": 2, "name": "Butt / mitre, 3 mm wall", "speed": 45, "amps": 135, "volts": 18.5, "weave_mm": 0, "weave_hz": 0,
         "crater_s": 0.4, "crater_a": 100, "crater_v": 17, "work": 0, "travel": 5, "qualified": False},
        {"no": 3, "name": "Outside corner", "speed": 55, "amps": 130, "volts": 18.5, "weave_mm": 0, "weave_hz": 0,
         "crater_s": 0.3, "crater_a": 100, "crater_v": 17, "work": 0, "travel": 5, "qualified": False},
    ],
}

# W1SET / W2SET ranges, Arc Welding AS Language Reference Manual 90209-1023, 2-3 and 2-5
RANGES = {
    "no": (1, 20), "speed": (1, 999), "amps": (0, 999), "volts": (0, 100), "weave_mm": (0, 160), "weave_hz": (0, 4),
    "crater_s": (0, 10), "crater_a": (0, 999), "crater_v": (0, 100),
}


def merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


class Cell:
    def __init__(self, data=None):
        self.data = merge(DEFAULTS, data or {})

    # ---- files -----------------------------------------------------------
    @classmethod
    def load(cls, path):
        if os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                return cls(json.load(f))
        return cls()

    def save(self, path):
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2)
        os.replace(tmp, path)

    # ---- views -----------------------------------------------------------
    def __getitem__(self, k):
        return self.data[k]

    @property
    def arm(self) -> Arm:
        r = self.data["robot"]
        return Arm(base_z0=float(r["base_z0"]), lo=tuple(map(float, r["limits"]["lo"])), hi=tuple(map(float, r["limits"]["hi"])))

    @property
    def axes(self) -> int:
        return int(self.data["robot"]["axes"])

    @property
    def n_ext(self) -> int:
        return max(0, self.axes - 6)

    @property
    def T_tool(self) -> np.ndarray:
        return T_from_xyzoat(self.data["tool"]["xyzoat"])

    @property
    def home(self) -> np.ndarray:
        return np.array(self.data["robot"]["home"], float)

    def schedule(self, no):
        return next((s for s in self.data["schedules"] if int(s["no"]) == int(no)), None)

    def problems(self) -> list[str]:
        """Settings that cannot work."""
        out = []
        r = self.data["robot"]
        lim, full = r["limits"], Arm()
        if len(lim["lo"]) != 6 or len(lim["hi"]) != 6:
            return ["The joint limits need six values each."]
        for j, (lo, hi, a, b) in enumerate(zip(lim["lo"], lim["hi"], full.lo, full.hi), 1):
            if not a - 1e-6 <= lo < hi <= b + 1e-6:
                out.append(f"JT{j} limits {lo:g} to {hi:g} do not fit the BA006L ({a:g} to {b:g}).")
        if not 6 <= self.axes <= 18:
            out.append("Number of axes must be 6 to 18.")
        if len(r["home"]) != 6:
            out.append("The home pose needs six joint values.")
        elif not self.arm.within(self.home)[0]:
            out.append("The home pose is outside the joint limits.")
        if len(self.data["tool"]["xyzoat"]) != 6:
            out.append("TOOL needs X Y Z O A T.")
        seen = set()
        for s in self.data["schedules"]:
            if s["no"] in seen:
                out.append(f"Schedule number {s['no']} is used twice.")
            seen.add(s["no"])
            for k, (lo, hi) in RANGES.items():
                v = s.get(k, 0)
                if not (isinstance(v, (int, float)) and lo <= v <= hi):
                    out.append(f"Schedule {s.get('no')}: {k} must be {lo} to {hi}.")
        m = self.data["motion"]
        for k in ("approach", "retract", "near", "proof_offset"):
            if not m[k] > 0:
                out.append(f"Motion setting {k} must be above zero.")
        return out
