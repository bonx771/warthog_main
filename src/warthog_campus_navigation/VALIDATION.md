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

- Release build succeeded in `warthog/build_3d`, with output in `warthog/devel_3d`.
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
