# Does cad2as agree with the Stellar folder?

Checked 2026-12-01 against every file in the folder. `tests/test_folder.py` repeats the comparisons marked *tested*.

| File | What it says | cad2as |
| --- | --- | --- |
| Machine Manuals 90202-1144DEB, 3.2 | BA006L arm lengths, joint ranges, speeds | Same numbers, *tested* |
| 90202-1144DEB, 9.1 | Tool must not hit the robot's own arm | Checked since 1.2. Before, the example folded the torch body onto the forearm (JT5 -130) |
| 90202-1144DEB, 8.3 | Wrist load: 6 kg; JT4, JT5 12 Nm; JT6 3.75 Nm | **Not checked by the program**, see below |
| 90205-1162DEB | Maintenance | Nothing to comply with |
| Controller Manuals 90210-1175, 90210-1178 | Servo gain change, soft absorber (options) | Not used, *tested*. The ninth axis needs an E controller, as assumed |
| Robotic Welder Photos | Panasonic YD-500GL5, track, two positioners | Arc process, 9 axes. Positioners, track and beam have no dimensions in the folder, so they are not modelled |
| Robotic Welder Photos | Start buttons at each station | Not used. Programs are started from the pendant, or called by the integrator's program |
| Fusion Output, torch | Wire tip, body, 22 degree neck | Same, *tested*. Its README says the bend is a guess, so TOOL is too |
| Fusion Output v4 to v6, sensor arm | Clamps, backplate, shelf, Gocator lifted 70 degrees | Covered within 1 mm, *tested*. Before 1.2 the shape missed up to 33 mm and left out clamps and electronics |
| Arduino | Output OFF = sensor up, 1.25 s to move | Switches it off and waits 1.5 s, *tested*. Needs `USE_ROBOT_INPUT 1`; nothing reports that the arm is up |
| Gocator data sheets, sample pictures | Profile sensor for gap and flush | Not used to find or inspect seams. The sample corner looks thinner than the 3 mm of the starting schedules |
| Laser welder manual (SUP23T) | Handheld laser | Output mode only, see README "Which welder" |

Not in the folder: the integrator's manual, the Panasonic manual, any program from the controller.

## Wrist load with the sensor arm

Estimated from the CAD volumes, the data sheet mass of the Gocator (0.8 kg) and 150 g of bolts, without a battery:

| | Sensor arm alone | Limit | Left for the torch |
| --- | --- | --- | --- |
| Mass | 1.6 kg | 6 kg | 4.4 kg |
| JT4, JT5 torque | 6.1 Nm | 12 Nm | 5.9 Nm: about 2 kg at 170 mm from the flange |
| JT6 torque | 1.7 Nm | 3.75 Nm | 2 Nm |
| JT5 inertia | 0.26 kgm2 | 0.4 kgm2 | 0.14 kgm2 |
| JT6 inertia | 0.03 kgm2 | 0.07 kgm2 | 0.04 kgm2 |

Weigh the torch before fitting the arm, and enter the total load on the controller (`WEIGHT`, or the tool registration).
Above the limits, ask Kawasaki first.
