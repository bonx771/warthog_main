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
