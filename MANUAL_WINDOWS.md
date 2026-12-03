# cad2as manual for Windows

CAD drawing in, weld program out, for the Kawasaki BA006L with the Panasonic YD-500GL5. This is [MANUAL.md](MANUAL.md) for a
Windows PC, with pictures: the same work, plus installing, starting and what to do when it does not start.

> [!WARNING]
> **Not yet run on the real robot.** First run of every program: 10 % speed, hand on the emergency stop.

cad2as is new on Windows. When something goes wrong, the black window usually says why: take a screenshot of it when you ask for help.

![The whole job at a glance. On the PC: install once, cell settings once per cell, plan every drawing, export AS. Then job.as goes on a USB stick to the robot: load, touch O X Y, prove it, weld, next parts](docs/images/manual/workflow.png)

[1 Install](#1-install-once) ·
[2 Start and stop](#2-start-and-stop) ·
[3 If it does not start](#3-if-it-does-not-start) ·
[4 The screen](#4-the-screen) ·
[5 Cell settings](#5-cell-settings-once-per-cell) ·
[6 Plan a job](#6-plan-a-job) ·
[7 First part](#7-first-part-at-the-robot) ·
[8 Next parts](#8-next-parts) ·
[9 If the robot stops](#9-if-the-robot-stops) ·
[10 Inventor files](#10-inventor-files) ·
[11 Limits](#11-limits)

## 1. Install, once

1. **Python.** On [python.org/downloads/windows](https://www.python.org/downloads/windows/), take the newest Python 3.13 that has a
   *Windows installer (64-bit)*. 3.12 works too. Not 3.14 or newer, not 32-bit, not ARM64. In the installer tick
   *Add python.exe to PATH*, then *Install Now*. A newer Python already on the PC can stay: cad2as looks for one it can use.
2. **Download** cad2as: on [github.com/wkdalswns0427/cad2as](https://github.com/wkdalswns0427/cad2as), *Code* > *Download ZIP*.
3. **Unblock** the ZIP: right-click it > *Properties* > tick *Unblock* > *OK*. Otherwise Windows treats every file in it as downloaded
   from the internet and may not start `run.bat`. No *Unblock* box: go on.
4. **Extract**: right-click the ZIP > *Extract All*, type `C:\` as the folder, *Extract*. cad2as is now in `C:\cad2as-main`.
   Keep it out of OneDrive (Desktop and Documents often are): the first start adds 400 MB of files.
5. **First start**: double-click `run.bat` in `C:\cad2as-main`. A black window opens and installs the CAD kernel (about 400 MB, a few
   minutes, needs the internet). It shows little while it works. Then the app opens in the browser: click *window frame* under
   *Samples* to see that it works.

**New version**: download and unblock the ZIP again, extract it to `C:\` and choose *Replace the files in the destination*. Your settings
(`cell.json`), jobs and programs (`out`) and the installed kernel (`.venv`) are not in the ZIP, so they stay.

## 2. Start and stop

Double-click `run.bat`. The app opens in the browser; Edge and Chrome both work.

![After double-clicking run.bat: the black window with the address cad2as runs at, and the app's start page in the browser](docs/images/manual/start-windows.png)

① **The black window is cad2as itself.** Keep it open while you work. The first three lines appear only at the first start.\
② **The app in the browser.** If no browser opens, type the address from the black window into one, usually `127.0.0.1:8765`.
Everything runs on this PC and nothing is uploaded to the internet.

**To stop**, save first, then close the black window. Changes not saved are lost. *Export AS* saves the job and its program;
*Jobs* saves the job alone:

<img src="docs/images/manual/jobs.png" width="560" alt="The Jobs dialog: Save this job, Open a job file, and the jobs saved on this computer">

① **Save this job** writes it to `C:\cad2as-main\out`.\
② **Open a job file** opens one from anywhere. Jobs saved here are listed under *Saved on this computer*, with *Open*.

## 3. If it does not start

| The black window says | Do |
| --- | --- |
| No usable Python found | Install Python as in 1.1. The window lists the Pythons it found: 3.14 and newer, 32-bit and ARM64 are not used |
| An Application Control policy has blocked this file | Windows blocks the CAD kernel, see below. The installation is fine: keep `.venv` |
| Installing failed | Check the internet connection, then start `run.bat` again |
| The CAD kernel could not be started, for any other reason | Delete the `.venv` folder in `C:\cad2as-main`, then start `run.bat` again |

A warning when you double-click `run.bat` (*Windows protected your PC*, or *The publisher could not be verified*) means the file still
counts as downloaded: right-click `run.bat` > *Properties* > tick *Unblock* > *OK*.

The page says *The cad2as program is not running*: the black window was closed. Start `run.bat` again and reload the page.

**An Application Control policy has blocked this file.** Windows refuses to load the CAD kernel because its files are not signed.
On a company PC a company policy does this: ask IT. On a private PC it is Smart App Control, under *Windows Security* >
*App & browser control* > *Smart App Control settings*. Microsoft offers no exception for single apps, so there are two ways on:

- Leave it on. Plan on a Mac or on another PC where cad2as runs, and bring the exported `.as` file to the robot.
- Turn it off, then start `run.bat` again. This switches off a protection of Windows, so it is the decision of whoever owns the PC.
  Microsoft says recent Windows updates allow turning it on again without reinstalling Windows.

## 4. The screen

The *window frame* sample with its finished job (*Jobs* > *Open a job file* > `C:\cad2as-main\samples\window_frame.job.json`):

![The cad2as window with every area numbered: job name, progress, buttons, lists, view tools, 3D view, details, checks and the run bar](docs/images/manual/screen.png)

① **Job name** (6 letters or digits at most), used for every program and point on the robot, and a title.\
② **Progress**: Drawing, Welds, Position, Check, Program. A tick when that part is done; click one to go there.\
③ **Open drawing**, **Jobs** (save, open), **Cell settings**, **Export AS**.\
④ **Lists**: *Steps* are the welds in the order the robot runs them, *Joints* are the places where parts meet, *Parts* are the bodies in
the drawing.\
⑤ **What a click in the view does**: *Select*, *Pick weld* (key W), *Waypoint* (P), *Corners* (C). Esc goes back to *Select*.\
⑥ **Look from**: *Fit* the part, the whole *Cell*, *Top*, *Front*, *Side*.\
⑦ **Show or hide** the robot, the joints and the path through the air.\
⑧ **The 3D view.** Left mouse button: turn. Right button: move. Wheel: zoom to where the mouse points. Orange numbers are the welds.\
⑨ **Details** of what is selected: a setup, a weld or a waypoint.\
⑩ **Checks**: green is done, yellow is to confirm, red is to fix. *Show AS* opens the program.\
⑪ **Run** plays the program on the robot model (Space starts and stops it). Drag the slider to any moment.

Ctrl+Z undoes, Ctrl+Shift+Z redoes. Delete removes the selected weld or waypoint.

## 5. Cell settings, once per cell

*Cell settings*, top right. The values come from the controller: type the command on the pendant keyboard or in KRterm.

| Page, in this order | Enter | Controller command |
| --- | --- | --- |
| Robot | Number of axes, home pose clear of both positioners, joint limits | `ID`, `ULIMIT`, `LLIMIT` |
| TOOL and torch | Six TOOL values, tick the box. Sensor arm on the torch: tick it | `TOOL` |
| WHERE test | Values of any bent pose, then *Compare* | `WHERE` |
| Schedules | Speed, amps, volts for your wall thickness | |

They are saved in `cell.json` in `C:\cad2as-main`. Six numbers copied from KRterm can be pasted into any box of a row: they fill the row.

<img src="docs/images/manual/cell-robot.png" width="560" alt="Cell settings, Robot page: page tabs, axes, home pose, joint limits with their box, Save">

① The pages. ② **Axes** as `ID` shows them. ③ **Home pose**: every program starts and ends here, so it must be clear of both
positioners. ④ **Joint limits**: the *Current* rows of `ULIMIT` and `LLIMIT`, then tick *These are the controller's limits*.
⑤ **Save**.

<img src="docs/images/manual/cell-tool.png" width="560" alt="Cell settings, TOOL and torch page: the six TOOL values, the box that confirms them, the sensor arm box, Save">

① The six values `TOOL` shows. ② Tick when they are the controller's own. ③ Tick if the sensor arm is on the torch. ④ **Save**.

<img src="docs/images/manual/cell-where.png" width="560" alt="Cell settings, WHERE test page: joint angles and position from WHERE, Compare, and the green result">

① JT1 to JT6 from `WHERE`. ② X Y Z O A T from the same `WHERE`. ③ **Compare**. ④ Green: the robot model matches the real arm.
The numbers in the picture are an example.

<img src="docs/images/manual/cell-schedules.png" width="720" alt="Cell settings, Schedules page: speed, amps and volts columns, the Proven boxes, Add schedule, Save">

① Speed (cm/min), amps and volts. ② Tick *Proven* once the schedule has been welded on scrap. ③ **Add schedule**. ④ **Save**.

## 6. Plan a job

### 6.1 Open a drawing

![The start page: Choose a file, Open by path, the samples, and Open drawing at the top](docs/images/manual/plan-open.png)

① **Choose a file**: a STEP file (`.step`, `.stp`), or drag it into the window. ② **Open by path**: for Inventor files, see
[10](#10-inventor-files). ③ **Samples** to try. ④ **Open drawing** does the same at any time.

Then type a job name at the top left (6 characters at most, ① in [the screen](#4-the-screen)).

### 6.2 Parts

<img src="docs/images/manual/plan-parts.png" width="316" alt="The Parts list: a Part, Fixture or Ignore menu and a Hide button for each body">

① Set clamps and jigs to **Fixture**: the torch keeps clear of them, but they are never welded. *Ignore* leaves a body out.
② **Hide** a body in the view to see behind it.

### 6.3 Position

![A setup selected: where the part is, Turn and Move, the corners O, X, Y, the box to tick, and the six boxes for POINT](docs/images/manual/plan-position.png)

Click the setup at the top of *Steps* (here *Front face*).

① **Flat** or **Upright**. ② **Turn** and **Move** until the part stands as it will in the cell. ③ **Corners O, X, Y**: three corners
you can touch with the wire tip. All welds are measured from them. *Suggest* picks three, *Pick* lets you click one in the view.
④ Tick **I can touch these three corners on the real part**. ⑤ Later, at the robot: the six numbers `POINT job.wf1` shows go here
([7](#7-first-part-at-the-robot), step 5).

### 6.4 Joints and welds

![The Joints list: Add the ones the robot can reach here, Find and Add for one joint, and that joint lit in the view](docs/images/manual/plan-joints.png)

① **Add the ones the robot can reach here** adds every joint the robot can weld with the part where it stands. ② Or one at a time:
*Find* shows it, *Add* adds it. ③ The joint under the mouse lights up in the view.

For any other edge, use *Pick weld*:

<img src="docs/images/manual/plan-pick.png" width="480" alt="Pick weld: one edge picked and drawn yellow, and the Make weld button">

① **Pick weld**. ② Click the edge: it turns yellow. Touching edges can be picked together for one pass. ③ **Make weld** (or Enter).
*Done* goes back to *Select*.

### 6.5 Steps: order, direction, torch

![Weld 7 selected in Steps and zoomed in the view, its details on the right: Reverse, schedule and torch angles](docs/images/manual/plan-steps.png)

① **Drag** a weld up or down to change the order. Click it to see its details; double-click to zoom to it. *Shorten path*, under
each setup, puts its welds in the shortest order. ② **Reverse**: weld the seam the other way. ③ **Schedule**: speed, amps and volts
from *Cell settings*. ④ **Torch angles**: empty boxes use the schedule's.

### 6.6 Waypoint, if needed

![A waypoint added after weld 7: its arrows in the view and its X Y Z on the right](docs/images/manual/plan-waypoint.png)

① **Waypoint**, then click the part where the torch should pass: the waypoint is put 100 mm above that spot, after the selected weld.
② Drag the arrows to move it. ③ Or type X Y Z.

### 6.7 Other side

![The second setup, Back face, positioner turned 180: its place in Steps, Add setup, and Turn](docs/images/manual/plan-setup.png)

① Each setup is one position of the part, with its own corners and welds. ② **Add setup** for the other side. ③ **Turn** the part as
it will be turned on the positioner, then add the welds of this side as in 6.4.

### 6.8 Checks and Run

![The checks after a bad torch angle on weld 7: a red one, a yellow one, Show AS, and Run](docs/images/manual/plan-checks.png)

① **Red: fix it.** Click it to go to that weld. Here weld 7's torch angle puts the nozzle into the work. ② **Yellow: confirm it.**
Most are values in *Cell settings* not yet taken from the controller. ③ **Show AS** opens the program under the view.
④ **Run** plays the program on the robot model.

Green *AS file checked* (⑩ in [the screen](#4-the-screen)) means the written program was read back and run on the robot model.
*Show AS* follows the line being run:

![The robot model running weld 7 with the AS file open under it, the line being run highlighted](docs/images/run.png)

### 6.9 Export AS

<img src="docs/images/manual/plan-export.png" width="640" alt="After Export AS: where the file is saved, and the steps for this job at the robot">

① The program is saved as `C:\cad2as-main\out\<job>.as`, and the browser downloads a copy (*Downloads* folder). The job is saved too.
② What to do at the robot, with this job's names: the same steps as [7](#7-first-part-at-the-robot). ③ **Done**.

With red checks left, *Export AS* asks first. A program written anyway shows the open problems on the robot and pauses before it moves.

## 7. First part at the robot

Type on the pendant keyboard or in KRterm. `job` is your job name.

1. Older version loaded? Type the `DELETE/P` lines from the top of the file. **Never `DELETE` without `/P`**: it erases the touched corners.
2. Copy `job.as` onto a USB stick and plug it in at the robot: `USB_LOAD job`. Or `LOAD job` in KRterm.
3. Park track and positioner. Touch the corners with the wire tip: `HERE job.o1`, `HERE job.x1`, `HERE job.y1`.
   Second setup: turn the positioner, touch `o2`, `x2`, `y2`.
4. `EXECUTE job.cal` checks the corners.
5. `POINT job.wf1`: type or paste the six numbers under *Position* (⑤ in [6.3](#63-position)). If a check turns red, fix it, export
   and load again.
6. Jog the arm clear. Every run starts with a move to the home pose.
7. `EXECUTE job.prf`: 10 mm off every seam, no arc. Watch torch, forearm and cables.
8. WELD OFF, `EXECUTE job`: the wire tip must run on every seam.
9. WELD ON, scrap part. Amps and volts on the Panasonic must match the schedule.

A second setup pauses the program: turn the positioner back to where it was touched, then CONTINUE. One weld alone: `EXECUTE job.w3`.

## 8. Next parts

| Case | Do |
| --- | --- |
| Same drawing, same stops | `EXECUTE job` |
| Other drawing, same stops | *Position* > *No touching*, enter the first job's frame (`job.wf1`). O at the same corner and height. Start with `.prf` |
| No stops | Touch every part, `EXECUTE job.cal` |
| Stops moved, torch bent or changed | Set TOOL, touch again |

<img src="docs/images/manual/next-notouch.png" width="380" alt="Position of a second job held by the same stops: No touching ticked, the first job's frame, and the box to tick">

A second drawing (`frame2`) in the stops of a first (`frame1`): ① tick **No touching**, ② enter the first job's frame, here
`frame1.wf1`, ③ tick once O, X and Y are at the same places on the fixture as for the first job.

## 9. If the robot stops

| Message | Do |
| --- | --- |
| active TOOL is not the planned TOOL | Select the right tool, or correct Cell settings and export again |
| variable is not defined | Touch the corners, run `job.cal` |
| taught corners do not match the drawing | Wrong corner, wrong part or bent wire: touch again |
| JT7 is at ..., corners were touched at ... | Move that axis back, then CONTINUE |
| planning errors left open | Fix the red checks, export again |

More: [docs/at_the_robot.md](docs/at_the_robot.md)

## 10. Inventor files

| Situation | Do |
| --- | --- |
| Inventor on this PC | The start page says *Autodesk Inventor was found*. *Open drawing* converts a part (`.ipt`) by itself. An assembly (`.iam`): *Open by path*, so Inventor finds its parts. Converting can take a while when Inventor has to start |
| A STEP file next to the Inventor file | *Open by path* on `frame.iam` uses `frame.stp` from the same folder, and refuses it if it is older |
| No Inventor here | In Inventor: *File* > *Export* > *CAD Format* > STEP, or the iLogic rule in `inventor_tools`. Fusion opens `.ipt` and `.iam` too. Then open the `.stp` |

<img src="docs/images/manual/bypath.png" width="560" alt="Open by path with C:\Drawings\frame.iam pasted in, and the Open button">

① Paste the whole path: right-click the file in Explorer > *Copy as path* (Windows 10: hold Shift while right-clicking). ② **Open**.
Converting with Inventor follows Autodesk's API reference and has not yet been tried on a PC with Inventor.

