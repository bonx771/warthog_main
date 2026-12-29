# Warthog campus navigation through move_base

This is a new ROS Noetic package in `/home/cuong/warthog`. The existing launch,
source, parameter and waypoint files are not edited. The two entry points are
new files in `outdoor_waypoint_nav/launch/outdoor`.

## Build once

Use a separate build/devel space so existing generated files are preserved:

```bash
cd /home/cuong/warthog
source /opt/ros/noetic/setup.bash
source /home/cuong/warthog_full/devel/setup.bash --extend
source /home/cuong/warthog/devel/setup.bash --extend
catkin_make --build build_3d -DCATKIN_DEVEL_PREFIX=/home/cuong/warthog/devel_3d \
  -DCATKIN_WHITELIST_PACKAGES=warthog_campus_navigation -DCMAKE_BUILD_TYPE=Release
source /home/cuong/warthog/devel_3d/setup.bash --extend
```

The new CMake configuration adds libexec links inside `devel_3d` for the reused
underlay packages. This avoids catkin's executable shadowing when two devel
spaces share the same source tree, without modifying the original devel space.

The existing `outdoor_waypoint_nav`, `gps_pkg`, `imu_pkg`, `rslidar_sdk`,
navigation and robot_localization packages must already be built, as for
`final_teb.launch`. All campus sources and path data needed here are included
in this package; the exploration workspace does not need to be sourced.

## Run

The Warthog hardware/controller/twist_mux must already be running. Stop the
old campus/TEB navigation launches before starting this flow: it owns the
sensor drivers, EKFs and autonomous `/cmd_vel` output.

Source the same overlay above in both terminals, then:

```bash
# Terminal 1
roslaunch outdoor_waypoint_nav final_3D.launch
# Terminal 2
roslaunch outdoor_waypoint_nav scenario_final_3D.launch
```

Keep the vehicle stationary through the startup guard (12 seconds plus a
stable-heading window) and wait for navigation readiness and a GNSS datum.
The geographic waypoint layer still needs GNSS initialization; local LiDAR
navigation does not provide saved-map relocalization.

- `l`: begin a new route; only `waypoint_files/points_3D.txt` is replaced.
- Drive manually to each of the 3–5 points; stop and press `y` to record a
  point using 5 seconds of valid GPS samples (at least 5 distinct fixes).
  RTK is preferred; ordinary FIX/SBAS/GBAS is accepted without requiring RTK.
- `k`: finish collection. `r`: follow the route.
- `h`: stop and return through already traversed waypoints to WP1.
- `b`: reverse the route after the forward run has completed.
- `miss` / `fix`: retain the existing GNSS outage/recovery controls.

### Ordinary GPS collection and arrival

The 3D collector is separate from the old RTK-only collector. It accepts
finite, valid coordinates with known horizontal covariance and sigma up to
5 m on the selected GNSS stream. The variance of 4 m² in the receiver log
corresponds to sigma 2 m and is accepted. No-fix, stale, replayed and invalid
samples do not count. A quality change restarts the sample window so precise
RTK and ordinary GPS are not averaged together. Localization must remain
ready and the UTM/map/base_link transforms must exist.

The existing 0.10 m GPS-to-map projection check is retained for precise RTK.
Ordinary GPS uses `max(3 m, 2 * horizontal_sigma)` to allow the expected
GPS/EKF disagreement; a larger disagreement still rejects the point. This
does not improve the receiver's accuracy. Space ordinary-GPS waypoints well
apart (for example, more than 6 m for the default arrival radius).

With precise RTK, waypoint/final arrival radii remain 1.50/0.70 m. Ordinary
GPS or a subsequent GNSS outage uses a 3 m distance check against the fused
map-EKF pose, including HOME. This is an acceptance tolerance in the estimated
map, not a guarantee of 3 m physical accuracy. LiDAR obstacle and terrain
checks remain active. Starting with no valid GNSS/datum cannot initialize a
geographic route; once initialized, the existing odometry/IMU fallback remains.

Collection and coarse arrival settings can be adjusted on the scenario launch;
the controller forwards collection settings into its child launch:

```bash
roslaunch outdoor_waypoint_nav scenario_final_3D.launch \
  waypoint_allow_non_rtk:=true \
  waypoint_normal_max_horizontal_stddev_m:=5.0 \
  waypoint_normal_projection_distance_m:=3.0 \
  waypoint_sample_duration_sec:=5.0 \
  degraded_final_arrival_radius_m:=3.0
```

Set `waypoint_allow_non_rtk:=false` to require precise RTK for collection.
After changing collection settings, finish/stop the old collector and restart
the scenario before beginning a new route.

Heading recalibration from this scenario is disabled because the legacy
calibration writes old parameter files. Existing heading calibration values
are reused. Physical START is ignored by the new controller wrapper.

For an initial wheel test with output locked:

```bash
roslaunch outdoor_waypoint_nav final_3D.launch command_output_enabled:=false
rosservice call /command_guard_3d/set_enabled "data: true"
```

Lock output or assert the software stop:

```bash
rosservice call /command_guard_3d/set_enabled "data: false"
rostopic pub -1 /campus_3d/emergency_stop std_msgs/Bool "data: true"
```

Clear the software stop with `data: false`. The hardware emergency stop and
manual twist_mux priority remain necessary. A zero command requests stopping;
physical stopping distance must be measured on the real terrain.

## Data and algorithm

```text
raw LiDAR + wheel/IMU EKF + IMU roll/pitch
  -> campusSensorInterface: deskew, body self-filter, odom-frame registration
  -> campusTerrainAnalysis / campusTerrainAnalysisExt
  -> TerrainLayer in global and local costmaps
  -> GlobalPlanner (existing Dijkstra configuration)
  -> CampusLocalPlanner plugin
  -> /cmd_vel_raw_obstacle (Twist)
  -> command_guard_3d -> /cmd_vel -> existing Warthog command chain
```

The plugin ports the campus 343-primitive library, 10-degree angular search,
goal-direction preference, scale/range fallback and lookahead yaw controller
into `nav_core::BaseLocalPlanner`. It receives `setPlan`, follows nearby points
along the global route, and reports arrival only at the current move_base goal.
It is an adapted implementation; the old `localPlanner/pathFollower` binaries
are not running alongside move_base.

The steering update groups the 343 primitives by their 7 common starts. It
scores both the near segment and multiple samples along the continuation
against global-plan segments, and penalizes near curvature and heading error.
The follower receives the group's short start segment; the full continuation
must pass the fixed-body terrain checks first. The retained continuation is
stored in odom, trimmed and checked against fresh terrain each cycle. A new
path replaces a valid retained path when its score improves by more than
`max(0.04, 0.12 * retained_score)`. A new waypoint clears that history. These
are adapted group-selection costs, not the upstream correspondence-vote score.

The initial steering update retains the campus 0.1 rad translation threshold,
0.8 m lookahead and 2.5 yaw gain. It addresses unstable steering inputs first.
The acceleration ramp for a new waypoint starts from measured odometry.
Inspect the new per-cycle diagnostic stream during a field test:

```bash
rostopic echo /move_base/CampusLocalPlanner/diagnostics
```

It reports the group, retained/new path, heading error, target/output/measured
velocities, compute time, command gap and path-switch count. Stop reasons are
also published there. Build and source `devel_3d` in both launch terminals to
load this update; restart both entry launches after replacing the libraries.

Collision checks use the fixed 1.52 x 1.38 m body with 0.06 m padding, including
rotation and the short commanded-motion envelope. Path scaling never shrinks
the vehicle. Raster cell extent is included conservatively. Terrain costs
include ground-relative obstacle height, fitted slope and plane residual;
cross-slope is checked relative to candidate body heading. These are geometric
checks, not a suspension, wheel-contact, friction or rollover dynamics model.

Campus defaults retained: lidar translation `(0, 0, 0.93)` from base_link,
0.50 m/s, 0.50 rad/s, acceleration 0.40 m/s², lookahead 0.8 m, path scales
1.25 down to 0.75, obstacle threshold 0.15 m, roll/pitch stop at 30 degrees.
New provisional terrain limits are 25-degree slope, 20-degree cross-slope,
0.10 m roughness and 0.20 m adjacent step. These require field validation.

Differences from the old campus launch:

- No static map->odom or saved-map alignment; the global GNSS EKF owns that TF.
- Terrain remains in continuous odom, and the global layer transforms it to map.
- A body box replaces the 2 m circular point exclusion; nearby outside-body
  obstacles remain visible.
- Dynamic returns are retained (`clearDyObs=false`); extended terrain has a
  1-second decay instead of 10 seconds to limit old moving-object trails.
- Sensor/command stamps and receipt time are checked before velocity output.
- The follower owns heading and acceleration; the old TEB smoother and its
  breakaway/minimum-speed assist are not launched.
- Route collection uses a new file; old waypoint routes remain available.

## Settings and diagnostics

`final_3D.launch` exposes `max_speed`, `max_yaw_rate`, `two_way_drive`,
`lidar_x/y/z`, `max_slope_deg`, `max_cross_slope_deg`,
`require_observed_ground`, `command_output_enabled`, `launch_rviz`, and
sensor/localization startup flags. Sensor extrinsics must match the real robot.
Use `publish_sensor_extrinsics:=false` if the robot already provides these TFs.

```bash
rostopic echo /move_base/CampusLocalPlanner/status
rostopic echo /command_guard_3d/status
rostopic hz /campus_3d/registered_scan
rostopic hz /campus_3d/terrain_map
rostopic hz /campus_3d/terrain_map_ext
rosparam get /move_base/base_local_planner
```

Topics for RViz: `/campus_3d/registered_scan`, `/campus_3d/terrain_map`,
`/move_base/NavfnROS/plan`, `/move_base/CampusLocalPlanner/local_plan`,
`/move_base/global_costmap/costmap` and collected-waypoint markers.

The default matches campus `noDataObstacle=false`: **unobserved ground is not
automatically blocked**. Therefore holes, drop-offs, water, sensor occlusion and
overhangs are not guaranteed safe. `require_observed_ground:=true` requires
ground support near all four wheel positions outside the immediate footprint;
validate LiDAR ground visibility before using it, because sensor blind zones
can prevent motion. Three to five sparse waypoints are destinations, not proof
of a traversable corridor; global planning only knows observed local terrain.

## Validation

```bash
catkin_make --build build_3d -DCATKIN_DEVEL_PREFIX=/home/cuong/warthog/devel_3d \
  -DCATKIN_WHITELIST_PACKAGES=warthog_campus_navigation \
  run_tests_warthog_campus_navigation
catkin_test_results build_3d/test_results/warthog_campus_navigation
```

The core tests cover primitive loading, flat ground, body width, swept corners,
slope, cross-slope, unknown-ground policy, obstacle paths, enclosure and fixed
vehicle size. Hardware-free ROS checks are described by the integration test
script in `test/`; they must run against an isolated ROS master and cannot
certify real hardware behavior.

```bash
source /home/cuong/warthog/devel_3d/setup.bash
python3 /home/cuong/warthog/src/warthog_campus_navigation/test/run_integration.py
```

The integration script starts its own localhost master, disables all hardware
drivers, publishes only to a private test velocity topic, supplies synthetic
LiDAR/IMU/odometry/GNSS, and uses a temporary waypoint file. It checks the full
perception-to-command path, loss of LiDAR, GNSS outage, obstacle clearing,
emergency stop, enable/disable, action cancellation, three geographic waypoints
and HOME. It shuts down only its own process groups on exit.
