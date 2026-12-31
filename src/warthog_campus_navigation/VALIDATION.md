# Validation of the localization on 2026-12-31 (recorded drives, simulation, standing robot)

**Cause of the drift between GPS and IMU + wheels:** the GPS was good (RTK fixed, 1.4 cm). The zero
of the IMU heading had changed while the robot was off between 14:48 and 20:38, the constant in
`navsat_params.yaml` had not. True heading minus IMU heading, from the RTK tracks:

| Drive | 30/12 14:45 | 31/12 14:43 | 31/12 20:59 | 31/12 21:02 |
|---|---|---|---|---|
| Offset | -90.2 | -89.0 | -122.4 | -122.2 deg |
| `navsat_params.yaml` | -88.8 | -88.8 | -88.8 | -88.8 deg |

Within one evening the zero stayed: matching LiDAR scans gave -121.7 deg an hour later. After a
gyrocompass it has always been -90 within 2 deg.

`heading_align.py` with the four recorded drives: 10 m of RTK are right within 3.5 deg, 30 m within
1.2 deg; the check after 5 m was off by 7 deg at most, so its limit of 15 deg gives no false
alarm. GPS against IMU + wheels in the 21:02 drive: 4.19 m on average before, 0.37 m now.

**A second fault, in the odom EKF:** it dropped wheel speeds more than 2 sigma from its own
prediction. When the robot stopped hard on 30/12 it dropped the zeros, drove on by 7 m while the
robot stood, and jumped back 2.8 m beside the true place. `final_3D.launch` now always takes the
wheel speed (`wheel_speed_rejection`), corrects the wheel distance by 2 % (`wheel_distance_scale`)
and lets ordinary GPS pull the position within about 100 s instead of 10 s (`fused_sigma_factor`).

The 227 m drive of 30/12 through the real gate, navsat, EKFs and `heading_align.py`, with the GPS
made worse after 40 s. Error of the map position against RTK, mean / largest, in m:

| GPS | GPS alone | Before | Wheel speed always taken | All changes |
|---|---|---|---|---|
| RTK | 0 | 0.08 / 1.01 | 0.07 / 1.07 | 0.07 / 1.12 |
| FLOAT, wanders by 1 m | 1.37 / 2.71 | 1.43 / 7.57 | 1.25 / 2.60 | 0.87 / 1.64 |
| Ordinary, wanders by 1.5 m | 2.12 / 4.52 | 2.05 / 7.05 | 1.89 / 3.91 | 1.15 / 2.19 |
| The same with jumps of 15 m | 3.45 / 19.5 | 2.43 / 7.52 | 2.25 / 4.45 | 1.36 / 2.24 |
| The same, gone for 50 of every 80 s | 2.12 / 4.52 | 2.30 / 8.65 | 1.95 / 4.03 | 0.89 / 1.79 |
| Wanders by 4 m, reports 1 m | 5.55 / 11.7 | 5.12 / 9.43 | 5.03 / 9.43 | 2.71 / 4.91 |
| None at all | - | 9.46 / 11.5 | 2.41 / 3.92 | 0.79 / 1.18 |

The 2 % and the 100 s were chosen with drives that include this one, so expect a little less on
others. A fault of the GNSS gate was found on the way: when its last fix came without fresh odometry
and GPS was then away for more than 2 s, it rejected GPS for the rest of the run. Corrected.

`/odometry/encoder` (display and evaluation) turned 6 to 15 % too much; with `encoder_yaw_scale` 0.89
its mean distance to IMU + wheels in the 227 m drive falls from 29 m to 3 m.

**Simulation:** 13 cases of `launch_simulation.py` and `run_integration.py` with one and two launches
pass. Map heading within 0.2 deg. RTK, then ordinary GPS with a jump of 8.6 m and a loss of 10 s
(`gps_worse`): map position off by 0.47 m at most (1.21 m before the last changes). Wrong remembered
angle (`zero_changed`): everything stops after about 6 m, the second start is right.

**Real sensors, robot standing, GPS only FLOAT (1 m):** without a remembered angle the launch waits
and asks for the drive by hand. With it, it reaches `SẴN SÀNG`; the map position moves by 7 mm in a
minute, the heading by 0.04 deg. **Not yet driven with these changes on the real robot.**

# Validation of the single launch on 2026-12-31 (simulation)

`final_3D.launch` starts `scenario_final_3D.launch` by itself. Tested with
`test/launch_simulation.py`: real EKFs, navsat, guards, scenario and keyboard node,
simulated sensors and wheels, keys typed into a pseudo terminal. **Not yet tried on
the real robot.** Same route of 38 m around two obstacles and back home:

| | One launch (3 runs) | Two launches (2 runs) |
|---|---|---|
| Distance to the last way point | 0.49, 0.87, 0.74 m | 0.84, 0.68 m |
| Distance to WP1 after HOME | 1.18, 0.88, 1.03 m | 0.77, 1.45 m |
| Smallest gap to an obstacle | 0.41, 0.60, 0.52 m | 0.29, 0.37 m |
| Heading error of the map | 0.2 deg | 0.2 deg |
| Report and CSV files | 7 | 7 |

Why the scenario waits: with an IMU that starts 25 s late, starting both launches at
once turned the map by 118 degrees and the robot drove 32 m the wrong way. With the
single launch the error was 0.2 degrees.

| Case | Result |
|---|---|
| Ctrl+C at 1 m/s, also while recording | last command after 0.05 s, stands after 0.4-0.8 m, no process left, terminal normal |
| Ctrl+C while waiting or while the scenario starts, closed terminal, start without a terminal | all processes end; up to 15 s while `navsat_transform` is still in its start delay |
| Ctrl+C at 32 moments of the start of `start_scenario_3d`, with and without a ROS master | it always ends within 2.2 s |
| Keys typed while waiting | ignored; `r` works after `SẴN SÀNG` |
| Arrow keys, Home, Ctrl+Z, Ctrl+S, Ctrl+\\ while driving | ignored |
| RTK 6 s late / never / GPS a minute late | waits / goes on after 15 s / waits, `r` refused until then |
| Required scenario node killed at 1 m/s | everything stops, the robot after 2.5 m (3.7 s) |
| `start_scenario_3d` killed at 1 m/s | everything stops, the robot after 0.4 m |
| `scenario_final_3D.launch` started as well | before the first one: that copy is used; after it: everything stops and says why |

`run_integration.py` passes with one launch, with `--two-launches` and with `--normal-gps`.

# Validation of the moving obstacles on 2026-12-31 (simulation and recorded scans)

`moving_obstacle_speed:=0.3`, off by default. The real robot was not driven with it.
In every scene the person keeps walking and never makes way.

Planner, follower and tracker code with a simulated robot, 88 runs each. "Hit"
means contact while the robot moves faster than 0.15 m/s:

| Scenes | Off | Only slowing down | Slowing down and dodging |
|---|---|---|---|
| Towards the robot, 0.7 and 1.4 m/s (16) | 16 hits | 16 hits | no contact, gap at least 1.05 m |
| Crossing, 0.7 and 1.4 m/s (32) | 6 hits | no contact | no contact, at least 0.91 m |
| Diagonal, 1 m/s (12) | 8 hits, 4 walked into the standing robot | no contact, at least 0.18 m | no contact, at least 1.44 m |
| Cyclist crossing, 3 m/s (12) | 8 hits | no contact | no contact, at least 0.42 m |
| Standing, or walking ahead (16) | no contact | no contact | no contact |

How far away the person has to be found for a head-on meeting (8 runs each,
contacts of any kind):

| Range of the tracker | 8 m | 10 m | 12 m | 14 m | 16 m |
|---|---|---|---|---|---|
| Person at 0.7 m/s | 3 contacts | 0 | 0 | 0 | 0 |
| Person at 1.4 m/s | 8 contacts | 7 | 1 | 1 | 0 |

Recorded scans of 2026-12-31 (3 x 100 s, 20 Hz): one person was followed for
55 s. Farthest first sight 9.2 m; few people were farther away in this recording, so
**the range on real data beyond about 9 m is not confirmed**. Partly hidden people
are reported only when they are fully in view. In 134 s of driving, 0.8 s were slowed by things that do not really move, and the path choice was affected for
2 s. A companion walking 1.5 m beside the robot also affects it (6 s of path
choice, 1 s of speed). The points in the bag reproduce the tracker's result in all
5999 scans.

Real nodes, `test/route_simulation.py` (gap to the body, slowest speed on the way):

| Scene | Off | On |
|---|---|---|
| `head_on`, 0.7 m/s | contact at 0.44 m/s | 1.61 m, 0.54 m/s |
| `head_on_fast`, 1.4 m/s | contact at 0.45 m/s | 0.97 m, 0.44 m/s; seeds 1-3: 1.12, 1.27, 0.97 m |
| `head_on`, `moving_obstacle_dodge:=false` | - | contact at 0.30 m/s |
| `crossing_fast`, 1.4 m/s | 0.13 m | 1.03 m, 0.44 m/s; seeds 1-2: 1.10, 1.02 m |
| `diagonal` | contact at 0.40 m/s | 1.56 m, 0.63 m/s |
| `cyclist`, 3 m/s | contact at 0.45 m/s | 0.93 m; down to 0.09 m/s for a moment in a sharp turn, not by the speed limit |
| `person`, `corners` | 0.65 m, 47.1 s | 0.70 m, 47.3 s |
| `slalom`, `door`, `straight`, `crossing`, `walker_ahead` | - | no contact |

One earlier run of `head_on_fast` (seed 1) with an overloaded computer took up to
0.7 s per plan: the robot nearly stood still at times and passed at 0.55 m. The other
seeds and the last two rows were run before the scoring was made faster.

`system_footprint_test`: 32/32, `moving_obstacles_test`: 10/10,
`test/run_integration.py`: passed (with the feature off, before the last change,
which only made the dodge scoring faster).

Not checked: the real robot, several people at once, somebody who changes
direction or stops in front of the robot.

# Validation of the smoother flow on 2026-12-30 (simulation only)

Changes: LiDAR echo filter, `max_yaw_rate` 0.8, rounded corners, straight in the
open, `arc_yaw_rate` 0.5. Isolated localhost masters, no drivers, output on a
private topic; the real robot was not driven. The simulated robot turns as
sluggishly as in the logs of 2026-12-29/30. "Before" are the sources of that
morning (commit 867f080).

Real nodes, `test/route_simulation.py`:

| Check | Before | Now |
|---|---|---|
| Same 15 obstacle scenes (person, corner_box, blocked_corner, door, slalom; seeds 1-3) | 448 s, 76 s below 0.5 m/s, 17 s in reverse, 1 contact, 1 not finished | 386 s, 32 s below 0.5 m/s, no reverse, no contact |
| All 35 runs of 16 scenes | - | 34 without contact; `passage` seed 3 grazed the wall at the entrance |
| 2.4 m passage behind a corner, 9 more runs each | passed beside it (2-3.5 m off the route) in 8 of 9 | through it in 9 of 9, clearance 0.25-0.35 m |
| Straight road with LiDAR echoes | false obstacles in every frame, not finished in 60 s | no false obstacle, 37 s |

Planner and follower code with a simulated robot, 0.1 s delay, 0.2 m map cells:

| Check | Before | Now |
|---|---|---|
| 100 scenes used for tuning | 3 contacts, 3 not finished | 0 and 0 |
| 100 further scenes, not used for tuning | 4 contacts | none, clearance at least 0.11 m |
| Assumed turn rate 0.3 / 0.4 / 0.5 / 0.6 / 0.8 rad/s | - | 0 / 0 / 0 / 1 / 2 contacts, 0.5 is the fastest without |

With `corner_preview_distance` and `direct_goal_angle` at 0, the planner result is
identical to before in 400 random scenes.

`system_footprint_test`: 27/27, `route_aim_test`: 9/9. `test/run_integration.py`:
passed, also with `--normal-gps`. `campus_core_test`: 10/11 as before.

Not checked: the real robot, a recorded LiDAR cloud (no bag was available), slopes
with the new settings.

# Validation of the straight-line flow at 1 m/s (simulation only)

Isolated localhost ROS masters, no drivers, output on a private topic. The real
robot was not driven for these checks. Closed loop with simulated LiDAR (1.2 m
blind zone, body occlusion, noise), drifting odom, GNSS, waypoints 2 m apart:

| Scene | Result |
|---|---|
| Straight route, 8 waypoints | no stop, 17 s (31 s at 0.5 m/s) |
| 90 degree corner | no turn on the spot, at least 0.67 m/s, 0.5 m past the corner |
| Winding route, start 60 degrees off | no turn on the spot |
| Obstacles between waypoints, on a waypoint, on an 8 degree slope | clearance 0.24-0.58 m |
| Empty 8 degree slope | no false obstacle, no stop |
| Parked car over two waypoints | passed, clearance 0.58 m, two short stops |
| 1.68 m gap (body 1.38 m) | passed without a stop, 0.12 m on each side |
| Stray returns moving with the robot | finished, 3 short stops |
| 1.3 m GNSS correction while driving | no stop |
| LiDAR loss for 6 s, emergency stop for 19 s | stop, then resume; no waypoint skipped |
| HOME | returns through the waypoints, clearance 0.43 m |
| Person stepping in 1.6 m ahead of the bumper | stops 0.02 m short, but drives on after about 5 s with the 1.2 m blind zone; waits until the person leaves with 0.4 m |

`system_footprint_test`: 23/23. `test/run_integration.py`: passed, also with
`--normal-gps`. `campus_core_test`: 10/11, `Campus.PlansAroundObstacle` fails; it
covers the former planner and also fails with the sources before this change.

The section below describes the former planner.

# Validation on 2026-12-29

- Release build succeeded in `warthog/build_3d`, with output in `warthog/devel_3d`
  (merged into `build` and `devel` on 2026-12-31).
- All 9 campus core tests passed.
- Full default launch configuration resolves all executables: 20 nodes in
  `final_3D.launch`, 8 nodes in `scenario_final_3D.launch`.
- XML, YAML and Python syntax checks passed for the added files.
- SHA-256 comparison of 2,191 pre-existing tracked source files matched the
  baseline recorded before this task. Existing user modifications were preserved.

The integration script passed against its own localhost master with hardware
drivers disabled and final velocity sent only to `/campus_3d/test_cmd`:

1. Both entry launches start and the nav_core plugin loads.
2. Synthetic raw LiDAR reaches registered scan, local terrain and extended terrain in odom.
3. Flat ground produces bounded forward commands.
4. A simulated GNSS outage preserves local navigation.
5. A near obstacle stops the full-body path; clearing the obstacle restores motion.
6. Stopping LiDAR forces zero while IMU and odometry remain fresh.
7. Restoring LiDAR restores navigation.
8. Emergency stop and release work.
9. Output disable and enable work.
10. Cancelling the move_base action stops motion.
11. The real scenario controller and child sender complete three geographic waypoints.
12. HOME returns through those waypoints to WP1.

Final integration logs: `/tmp/warthog_3d_test_9srg9hz3`.
The temporary ROS master, nodes and child launch processes were shut down.
No actual Warthog motion, sensor timing, traction, rollover margin or outdoor
traversability was validated. Unknown-ground policy and provisional terrain
thresholds are documented in README.md.
