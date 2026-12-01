# At the robot

Replace `f01` with your job name. Commands are typed on the keyboard screen of the pendant or in KRterm.

## Once per cell

1. `ID` and read the number of axes. Enter it under Cell settings > Robot.
2. `TOOL`, then ENTER at `Change?`. Enter the six values under Cell settings > TOOL and torch. Jog in tool coordinates: +Z must push the wire tip straight out along the wire.
3. Jog to any bent pose, type `WHERE`, copy both lines into Cell settings > WHERE test.
4. Jog to the planned home pose and check it is clear of both positioners at every angle.
5. `ULIMIT` and `LLIMIT`, ENTER at `Change?`. Copy the Current rows into Cell settings > Robot > Joint limits.
6. Sensor arm on the torch? Tick *Sensor arm fitted* under TOOL and torch, set its output under Process, set `USE_ROBOT_INPUT 1` in the
   Arduino sketch, and check the wrist load ([folder_check.md](folder_check.md)).

## Load

1. If an older version is on the controller, delete its programs only. The exact line is at the top of the AS file:
   `DELETE/P f01,f01.prf,f01.run,...`

   **Never use DELETE without /P.** It also erases the taught corners.
2. `USB_LOAD f01`, or `LOAD f01` in KRterm. Watch for "step format is incorrect". If it appears, choose 1 (delete and exit) and report the line.

## Touch the part

The robot cannot know where the frame is clamped, so three corners are touched by hand. Once per fixture is enough when stops hold
every part the same way:

| Situation | Touch? |
|---|---|
| First job in a fixture | Yes: O, X and Y |
| Next parts of the same drawing, held by the same stops | No |
| New version of the program loaded (`DELETE/P`, then `LOAD`) | No, unless the corners were changed in the app |
| Another drawing in the same fixture | No: tick *No touching* under Position and enter the first job's frame, for example `f01.wf1`. O must be at the same corner **and height** |
| Stops moved, torch changed or bent | Yes, after setting TOOL |
| Part only laid on the table, no stops | Yes, every part |

How to touch:

1. Park the track and the positioner.
2. Touch corner O with the wire tip at normal stick-out: `HERE f01.o1`. Then X: `HERE f01.x1`. Then Y: `HERE f01.y1`.
   Do not move the track or the positioner in between.
3. `EXECUTE f01.cal`. It prints taught and drawing distances. If it stops, touch the corners again.
4. `POINT f01.wf1`, ENTER at `Change?`. Paste the six values under Position in the app. If checks turn red, fix them, export and load again. The taught corners stay valid.

A second setup uses `o2`, `x2`, `y2` and `wf2`, touched with the positioner turned.

The controller remembers where the track and positioners stood. Before every weld the program compares (0.5 mm, 0.05 deg) and waits
with a message until they are back. Press CONTINUE after moving them. A positioner that does not hold the part can be unticked under
Position.

## First run

1. Monitor speed 10 %, hand on the emergency stop. Jog the arm clear of the part first: every program starts with a joint move to the home pose.
2. `EXECUTE f01.prf`. The wire tip follows every seam 10 mm off. Watch the torch neck, the forearm and the cables.
3. WELD OFF: `EXECUTE f01`. The wire tip must run on every seam.
4. WELD ON, scrap part. The amps and volts on the Panasonic must agree with the weld schedule.
   If not, the linearization (Aux 1404-1) or the source's individual/unified setting is not right for it.

One weld can be run alone with `EXECUTE f01.w3`. It welds if the last full run was `f01`, and only proves the path if it was `f01.prf`.

With the process set to *Output signal* the WELD key has no effect. Step 3 is then `EXECUTE f01.off` (on the seams, output stays off),
and `EXECUTE f01` switches the output on at every weld. If it stops inside a seam, do not press CONTINUE, because the output comes
straight back on: jog clear and start that weld again.

## When it stops

| Message | Meaning |
|---|---|
| active TOOL is not the planned TOOL | Another tool is selected, or Cell settings are wrong |
| variable is not defined (`f01.sig1`, `f01.e1`) | Corners not touched, or `f01.cal` not run since this version was loaded |
| the taught corners do not match the drawing | Wrong corner, wrong part, or bent wire |
| teach setup 1 and run f01.cal | The corners were changed in the app since teaching, or the last `f01.cal` stopped |
| JT7 is at ..., the corners were touched at ... | Move the track (JT8, JT9: positioner) there and CONTINUE, or touch again |
| JT7 moved while the corners ... were touched | Touch all three again without moving it |
| touch the corners of setup 1 with JT8 at ... | The setup drives the positioner there, so the corners must be touched there |
| touch the corners of f01 and run f01.cal | This job uses f01's frame and f01 was never touched, or its last `f01.cal` stopped |
| planning errors left open | The file was exported with problems. Read the program, then decide |
