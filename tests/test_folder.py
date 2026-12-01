"""Does the program agree with the other files in the Stellar folder?

Skipped for a file that is not on this computer.
"""
import re
from pathlib import Path

import numpy as np
import pytest

from cad2as import as_writer, cad
from cad2as.cell import Cell
from cad2as.collide import Torch, subdivide
from cad2as.robot import Arm
from test_as import build
from shapes import samples

STELLAR = Path(__file__).resolve().parents[2]
FUSION = STELLAR / "Fusion Output"
ASSEMBLY = FUSION / "v4_adjustable" / "Sensor_Retract_Arm_v4_assembly.step"
PIVOT, SWING = np.array([-55.0, 0, 245.0]), np.radians(70)       # arm swings 70 degrees (README_print_and_assembly.txt)


def need(p):
    if not p.exists():
        pytest.skip(f"{p.name} is not on this computer")
    return p


def flange(p):
    """Assembly coordinates -> flange coordinates: the top of the torch body sits on the flange, +Y towards the neck."""
    return np.stack([p[..., 1], -p[..., 0], p[..., 2] + 105.0], -1)


def lifted(p):
    d = p - PIVOT
    c, s = np.cos(SWING), np.sin(SWING)
    return np.stack([c * d[..., 0] - s * d[..., 2], d[..., 1], s * d[..., 0] + c * d[..., 2]], -1) + PIVOT


@pytest.fixture(scope="module")
def assembly():
    return cad.load(str(need(ASSEMBLY)))


# ---- Machine Manuals/90202-1144DEB.pdf, section 3.2 (BA006L) ------------------------------------

def test_robot_data_is_the_manuals():
    a = Arm()
    assert a.lo == (-165, -90, -175, -180, -135, -360) and a.hi == (165, 150, 90, 180, 135, 360)
    assert a.vmax == (210, 210, 220, 430, 430, 650)
    assert (a.d1, a.a1, a.a2, a.a3, a.d4, a.d6) == (430, 165, 820, 210, 1030, 115)
    c = Cell()
    assert tuple(c["robot"]["limits"]["lo"]) == a.lo and tuple(c["robot"]["limits"]["hi"]) == a.hi
    assert c.axes <= 9                                     # "Only E series controller can specify the 9th axis" (90210-1178DED)


# ---- Fusion Output ------------------------------------------------------------------------------

def test_tool_and_torch_body_come_from_the_torch_in_the_assembly(assembly):
    by = {s.name: assembly.triangles({s.id}).reshape(-1, 3) for s in assembly.solids}
    torch = flange(next(v for k, v in by.items() if k.startswith("REF Torch") and np.ptp(v[:, 2]) > 300))
    tip = flange(next(v for k, v in by.items() if k.startswith("REF Torch") and np.ptp(v[:, 2]) < 20))
    c = Cell()
    tool = c["tool"]["xyzoat"]
    centre = (tip.min(0) + tip.max(0)) / 2
    assert np.linalg.norm(centre - tool[:3]) < 0.3
    assert abs(torch[:, 2].min()) < 0.01 and abs(np.abs(torch[:, 0]).max() - c["torch"]["body"][0]["r"]) < 0.1
    # the round end face of the 30 mm neck is seen tilted by the neck angle
    end = torch[torch[:, 2] > 523]
    assert abs(np.degrees(np.arccos(np.ptp(end[:, 1]) / 30.0)) - tool[4]) < 1.0


def test_sensor_shape_covers_every_part_of_the_lifted_arm(assembly):
    T = Torch(Cell({"torch": {"sensor": {"on": True}}}))
    parts = []
    for s in assembly.solids:
        if "Torch" in s.name or "COMPOUND" in s.name:       # the torch itself, the laser fan
            continue
        t = assembly.triangles({s.id})
        moves = s.name.startswith(("F07", "F08", "SOLID"))  # arm, its doubler, the Gocator
        parts.append((s.name, lifted(t) if moves else t))
    for f in ("v6_closer_main_clamp/step/F01_Main_clamp_A_v6.step", "v6_closer_main_clamp/step/F02_Main_clamp_B_v6.step",
              "v5_bolted_clamps/step/F04_Second_clamp_A_bolted.step", "v5_bolted_clamps/step/F05_Second_clamp_B_bolted.step"):
        parts.append((f, cad.load(str(need(FUSION / f))).triangles()))
    assert len(parts) > 30
    for name, t in parts:
        t = subdivide(t, 12.0)
        p = flange(np.concatenate([t.reshape(-1, 3), t.mean(1)]))
        out = np.min([np.linalg.norm(p - c, axis=1) - r for c, r in zip(T.C, T.R)], axis=0).max()
        assert out < 1.0, f"{name} sticks out {out:.1f} mm"


def test_lifted_sensor_is_out_of_the_way_of_the_weld(assembly):
    T = Torch(Cell({"torch": {"sensor": {"on": True}}}))
    tip = np.array(Cell()["tool"]["xyzoat"][:3])
    m = np.array(["Sensor" in n for n in T.N])
    assert (T.C[m, 2] + T.R[m]).max() < tip[2] - 90         # well behind the wire tip


# ---- Arduino ------------------------------------------------------------------------------------

def test_robot_output_means_what_the_arduino_expects():
    ino = need(STELLAR / "Arduino" / "StellarSensorArm" / "StellarSensorArm.ino").read_text(errors="ignore")
    wiring = need(STELLAR / "Arduino" / "StellarSensorArm" / "WIRING.txt").read_text(errors="ignore")
    assert "Output OFF = D3 HIGH = sensor UP (weld)" in wiring
    assert re.search(r"ArmState want = \(stable == LOW\) \? STATE_DOWN : STATE_UP", ino)
    move = int(re.search(r"MOVE_TIME_MS\s*=\s*(\d+)", ino).group(1)) + 50      # plus the input filter
    cell = Cell({"process": {"sensor_signal": 12}})
    text = build(samples.t_joint(), lambda j: j.length > 200, cell)[4].replace("\r", "")
    run = text[text.index(".PROGRAM f01.run()"):]
    up = re.search(r"  SIGNAL -12\n  TWAIT ([\d.]+)\n  CALL f01.init\n", run)
    assert up and float(up.group(1)) * 1000 >= move
    assert "SIGNAL 12" not in text                                             # the program never lowers it
    assert run.index("SIGNAL -12") < run.index("JMOVE")


# ---- Controller Manuals: options the program must not depend on -----------------------------------

def test_no_soft_absorber_or_gain_change_is_used():
    text = build(samples.t_joint(), lambda j: j.length > 200)[4]
    assert not re.search(r"^\s*(SA(START|GAIN|XYZ|TXYZ|GRAV)|CGN(START|GAIN|GRAV))\b", text, re.M)


# ---- photo 13 and 20: Panasonic YD-500GL5 ----------------------------------------------------------

def test_default_process_is_the_arc_welder():
    c = Cell()
    assert c["process"]["kind"] == "arc"
    for s in c["schedules"]:
        assert 60 <= s["amps"] <= 500 and 60 <= s["crater_a"] <= 500            # GL5 output range
    text = build(samples.t_joint(), lambda j: j.length > 200)[4]
    assert "LWS" in text and "RUNMASK" not in text and as_writer.__doc__
