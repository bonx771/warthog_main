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
