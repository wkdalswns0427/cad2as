# cad2as manual

CAD drawing in, weld program out, for the Kawasaki BA006L with the Panasonic YD-500GL5.

**Not yet run on the real robot.** First run of every program: 10 % speed, hand on the emergency stop.

## 1. Start

Double-click `run.command`. The app opens in the browser. Keep the terminal window open; Ctrl+C there stops the app.

On Windows: [MANUAL_WINDOWS.md](MANUAL_WINDOWS.md).

## 2. Once per cell: *Cell settings*

| Page, in this order | Enter | Controller command |
| --- | --- | --- |
| Robot | Number of axes, home pose clear of both positioners, joint limits | `ID`, `ULIMIT`, `LLIMIT` |
| TOOL and torch | Six TOOL values, tick the box. Sensor arm on the torch: tick it | `TOOL` |
| WHERE test | Values of any bent pose, then *Compare* | `WHERE` |
| Schedules | Speed, amps, volts for your wall thickness | |

## 3. Plan (computer)

1. **Open drawing**: a STEP file. Type a job name at the top left (6 characters at most).
2. **Parts**: set clamps and jigs to *Fixture*.
3. **Position**: *Flat* or *Upright*, then *Turn* and *Move* until the part stands as in the cell. Check corners O, X, Y, then tick
   *I can touch these three corners*.
4. **Joints**: *Add the ones the robot can reach here*. For any other edge: *Pick weld*, click it, *Make weld*.
5. **Steps**: drag to change the order. Click a weld to change its schedule, direction or torch angles.
6. **Waypoint**, if needed: click where the torch should pass, then drag the arrows.
7. **Other side**: *Add setup*, turn the part, add its welds.
8. **Checks**: fix red, confirm yellow. *Run* plays the program.
9. **Export AS**: writes `out/<job>.as` and saves the job.

## 4. First part (robot)

Type on the pendant keyboard or in KRterm. `job` is your job name.

1. Older version loaded? Type the `DELETE/P` lines from the top of the file. **Never `DELETE` without `/P`**: it erases the touched corners.
2. `USB_LOAD job`
3. Park track and positioner. Touch the corners with the wire tip: `HERE job.o1`, `HERE job.x1`, `HERE job.y1`.
   Second setup: turn the positioner, touch `o2`, `x2`, `y2`.
4. `EXECUTE job.cal` checks the corners.
5. `POINT job.wf1`: paste the six numbers under *Position*. If a check turns red, fix it, export and load again.
6. Jog the arm clear. Every run starts with a move to the home pose.
7. `EXECUTE job.prf`: 10 mm off every seam, no arc. Watch torch, forearm and cables.
8. WELD OFF, `EXECUTE job`: the wire tip must run on every seam.
9. WELD ON, scrap part. Amps and volts on the Panasonic must match the schedule.

A second setup pauses the program: turn the positioner back to where it was touched, then CONTINUE. One weld alone: `EXECUTE job.w3`.

## 5. Next parts

| Case | Do |
| --- | --- |
| Same drawing, same stops | `EXECUTE job` |
| Other drawing, same stops | *Position* > *No touching*, enter the first job's frame (`job.wf1`). O at the same corner and height. Start with `.prf` |
| No stops | Touch every part, `EXECUTE job.cal` |
| Stops moved, torch bent or changed | Set TOOL, touch again |

## 6. If it stops

| Message | Do |
| --- | --- |
| active TOOL is not the planned TOOL | Select the right tool, or correct Cell settings and export again |
| variable is not defined | Touch the corners, run `job.cal` |
| taught corners do not match the drawing | Wrong corner, wrong part or bent wire: touch again |
| JT7 is at ..., corners were touched at ... | Move that axis back, then CONTINUE |
| planning errors left open | Fix the red checks, export again |

More: [docs/at_the_robot.md](docs/at_the_robot.md)

## 7. Limits

It avoids only what is in the drawing, and the robot itself. Track and positioners stand still while welding. No seam tracking:
gaps and distortion are not corrected.
