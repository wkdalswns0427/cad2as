# cad2as

Opens a CAD drawing, lets a person choose where to weld and which way the torch goes, and writes
the Kawasaki AS program for the BA006L cell.

![Python 3.10 to 3.13](https://img.shields.io/badge/python-3.10--3.13-3776ab)
![macOS, Windows not tested](https://img.shields.io/badge/platform-macOS%20%7C%20Windows%20%28not%20tested%29-lightgrey)
![Kawasaki BA006L](https://img.shields.io/badge/robot-Kawasaki%20BA006L-c8480a)

![cad2as with the window frame sample: weld 14 picked in the list, the robot model at that weld, what the planner chose for it, and the checks](docs/images/overview.png)

> [!WARNING]
> **Not yet run on the real robot.** First run of every program: 10 % speed, hand on the emergency stop.

How to use it, on one page: [MANUAL.md](MANUAL.md), or [MANUAL_WINDOWS.md](MANUAL_WINDOWS.md) on Windows, with pictures.
What to type at the robot: [docs/at_the_robot.md](docs/at_the_robot.md).

## Start

Needs Python 3.10 to 3.13 from [python.org](https://www.python.org/downloads/); on Windows, the 64-bit (x64) installer.
The first start installs the CAD kernel into `.venv` (about 400 MB, a few minutes).

- Mac: double-click `run.command`
- Windows: double-click `run.bat` (not tested). Installing step by step, and what to do when it does not start:
  [MANUAL_WINDOWS.md](MANUAL_WINDOWS.md)

The app opens in the browser. Everything runs on this computer and nothing is uploaded. Keep the terminal window open;
Ctrl+C there stops the app.

To look around first, open a sample from the start page: *t joint*, *tube on plate* or *window frame*. The window frame is also
there as a finished job with two setups and 32 welds: *Jobs* > *Open a job file* > `samples/window_frame.job.json`.

## Work flow

1. **Drawing.** Open a STEP file. The parts are listed under Parts; set clamps and jigs to Fixture so the torch avoids them.
2. **Welds.** Joints between parts are found by themselves. Add them from the list, click them in the view,
   or use *Pick weld* to click any edge. Drag the list to change the order.

   ![The Joints tab: the joints found in the window frame, grouped by kind, and the button that adds the ones the robot can reach](docs/images/joints.png)

3. **Waypoints.** Click *Waypoint* and then the spot the torch should pass. Drag it or type X Y Z.
   Between welds without a waypoint the program finds a clear way by itself.
4. **Position.** Pick three corners (O, X, Y) that can be touched with the wire tip. All welds are measured from them.
   Set *Flat* or *Upright* first, then check the corners, then tick *I can touch these three corners*: the step is done when every
   setup is ticked. They are touched once per fixture, not for every part: see [Touch the part](docs/at_the_robot.md#touch-the-part).
   For the other side of a frame, add a setup and turn the part.

   ![A setup selected: corners O, X and Y in the view and in the panel, the box to tick, and where the part stands](docs/images/position.png)

5. **Check.** Reach, joint limits, wrist flips, clearance and the AS file are checked after every change.
   *Run* plays the AS file on the robot model. *Show AS* opens the file under the view and follows the line being run.

   ![The robot model running weld 7 with the AS file open under it, the line being run highlighted, and the checks on the right](docs/images/run.png)

6. **Export AS.** Writes `out/<job>.as` and shows what to do at the robot. See also [docs/at_the_robot.md](docs/at_the_robot.md).

   <img src="docs/images/export.png" width="560" alt="The dialog after Export AS: delete older programs, load the file, check TOOL, touch the corners, then the proof run">

## Inventor files

`.ipt` (part) and `.iam` (assembly) are closed formats that only Autodesk software can read. 

- **Any computer:** in Inventor use File > Export > CAD Format > STEP, or the iLogic rule in `inventor_tools`.
  Fusion can also open the files and export STEP; for an `.iam`, upload it together with its parts.
- **STEP next to the file:** *Open by path* on `frame.iam` uses `frame.stp` in the same folder, and refuses it if it is older.
- **Windows with Inventor:** `.ipt` and `.iam` are converted automatically. Written from Autodesk's API reference, not yet tried on a PC with Inventor.

## Which welder

**On the robot: Panasonic YD-500GL5 (MIG/MAG).** It is named on its front (photo 20 in *Robotic Welder Photos.pdf*) and on the
integrator's own manual for this cell (photo 13: KLTBA006L-XZ9, Panasonic YD500GL5, 2024-06). The wire feeder, spool and bent MIG torch
are in photos 16, 21 and 22. The process setting *Arc* (W1SET, LWS, LWC, LWE) is made for it. Its manual is not in the Stellar folder.

**The only welder manual in the folder is for a handheld laser**, the Hongniu HM series (file name: 2000HM) with the SUP23T gun. Nothing in the photos or models
puts it on the robot. If it is ever mounted there, the setting *Output signal* can switch it, but its manual asks for more than that:

- The trigger is a contact across signal interface 1, pins 7 and 8. Gas and wire are started by the laser's own control box.
- It only fires while the copper nozzle touches the work and the clip is on (pins 5 and 6). The robot would have to ride the nozzle on the seam.
- Light comes up over a 200 ms switch delay and a 200 ms ramp, so stand still at least 0.4 s at the start.
- Class 4 laser: enclosure, door interlock and emergency stop must cut it in hardware.
- The fibre is 10 m long and must not bend tighter than 100 mm radius, which limits the track travel.
- Nozzle contact, wire direction and the gun's shape are not in the planner yet.

## Confirm before the first weld

These were worked out from the manuals, photos and models in the Stellar folder. The app shows a warning until each is confirmed.

| What | Assumed | How to confirm |
|---|---|---|
| TOOL | 0, 35.9, 544.9, 90, 21.8, -90, from the torch in the sensor-arm model, whose README calls the neck bend a guess. How it is turned on the flange is a guess too | Type `TOOL` on the controller, enter the values in Cell settings |
| Joint limits | The BA006L manual's | Type `ULIMIT` and `LLIMIT`, copy the Current rows into Cell settings |
| Wrist load | Not checked. The sensor arm alone takes about half of what JT4 and JT5 may carry | Weigh the torch, see [docs/folder_check.md](docs/folder_check.md) |
| Axes | 9 (arm, track, two positioners), from the photos | Type `ID` on the controller |
| Base origin | Mounting surface | WHERE test in Cell settings |
| Home pose | 0, -20, -110, 0, -50, 0 | Check that it is clear of both positioners |
| Weld schedules | Starting values for 3 mm steel. The mitre sample in the sensor maker's pictures looks thinner | Prove on scrap. Amps and volts on the Panasonic must agree with the schedule |

Everything in the table but the wrist load is set under *Cell settings*, top right in the app. Its *TOOL and torch* page:

<img src="docs/images/cell-settings.png" width="560" alt="Cell settings, TOOL and torch page: the six TOOL values, the box that confirms them, and the torch shape used for clearance">

How the program agrees with each file of the Stellar folder: [docs/folder_check.md](docs/folder_check.md).

## What protects the cell

- The program stops before moving if the active TOOL is not the planned one.
- It stops if the corners were not taught, do not match the drawing within 3 mm, or were taught for other corners.
- It waits if the track or a positioner is not where it was when the corners were touched.
- Track and positioners stay where the operator parked them unless a setup says otherwise.
- `<job>.prf` follows every seam 10 mm off without arc. The program never switches the arc on; the WELD key does.
- With *Output signal* the output goes off whenever the program stops, and `<job>.off` runs the seams with it off.
- Every exported file is read back by a separate interpreter and run on the robot model. It must stay on the drawing, clear of the work
  and clear of the robot's own arm.

## Limits

- Not yet run on the real controller. The instructions follow the AS manual (90209-1022DED) and arc welding manual (90209-1023DEB).
- Clearance knows the drawing, the torch, the sensor arm (tick it in Cell settings) and the arm. It does not know the positioners,
  clamps, cables, wire feeder or fence unless they are in the drawing as Fixture. A floor or table height can be set in Cell settings.
- The Gocator is only lifted out of the way. It is not used to find or inspect seams.
- Joints are found where parts touch within the fit-up gap. Parts drawn running into each other have no edge there to weld.
- Distortion and fit-up are not corrected. There is no seam tracking, and the corners are touched by hand. Kawasaki's touch sensing
  option (`XAC`) could do it with the wire if the controller has it (Aux 1404-10) and the contact signal is wired (1GN board, CN6).
- Track and positioners stand still while welding.

## Files

| Path | What |
|---|---|
| `cad2as/cad.py`, `joints.py`, `seam.py` | drawing import, joint finding, weld paths |
| `cad2as/robot.py`, `collide.py`, `plan.py` | BA006L kinematics, clearance, planning |
| `cad2as/as_writer.py` | writes the AS file |
| `cad2as/as_lang.py`, `verify.py` | reads AS back, checks and runs it |
| `cad2as/job.py`, `cell.py` | the job as plain JSON, and the cell settings |
| `cad2as/inventor.py`, `inventor_tools/` | Inventor files: conversion on a PC with Inventor, and the iLogic rule that writes STEP |
| `cad2as/server.py`, `static/` | the app |
| `samples/` | drawings to try, and an example job with its AS file |
| `tests/` | tests, and `fuzz.py` for random jobs |
| `docs/` | at the robot, the check against the Stellar folder, and the pictures for this README and MANUAL_WINDOWS.md |
| `cell.json`, `out/`, `work/` | your settings, jobs and programs, and copies of the drawings chosen or dropped in the browser |

## Command line

On Windows use `.venv\Scripts\python` in place of `.venv/bin/python`.

```sh
.venv/bin/python -m cad2as                       # start the app (the same as: serve)
.venv/bin/python -m cad2as joints part.step      # list the joints found in a drawing
.venv/bin/python -m cad2as generate job.json     # plan a saved job and write the .as file
.venv/bin/python -m cad2as check file.as         # syntax check of an AS file
```

`--help` after a command lists its options, for example `serve --help` for the port and the folder of `cell.json`, `out` and `work`.

## Tests

```sh
.venv/bin/pip install pytest
.venv/bin/python -m pytest
.venv/bin/python tests/fuzz.py 100               # random jobs
```
