# Warthog campus navigation through move_base

ROS Noetic package in `/home/cuong/warthog`. The entry points are
`final_3D.launch`, which starts `scenario_final_3D.launch` by itself, in
`outdoor_waypoint_nav/launch/outdoor`. `outdoor_waypoint_nav/src/gps_waypoint.cpp`
is shared with the older launches; its new behaviour is off unless enabled by
`send_goals_3D.launch`.

## Build

One build space for the whole workspace, `build` and `devel`:

```bash
cd /home/cuong/warthog
catkin_make
```

This package and the LiDAR driver always compile as Release, the others with the
build type of the workspace. The order of the workspaces (`warthog`, then
`warthog_full`) is stored in `build/CMakeCache.txt`, so it does not depend on what
the terminal has sourced. After deleting `build`, build once from a new terminal with:

```bash
catkin_make "-DCMAKE_PREFIX_PATH=/home/cuong/warthog/devel;/home/cuong/warthog_full/devel;/opt/ros/noetic"
```

All campus sources and path data needed here are included in this package; the
exploration workspace does not need to be sourced.

## Run

The Warthog hardware/controller/twist_mux must already be running. Stop the
old campus/TEB navigation launches before starting this flow: it owns the
sensor drivers, EKFs and autonomous `/cmd_vel` output.

Open a new terminal (`~/.bashrc` sources the workspace) and start everything there:

```bash
roslaunch outdoor_waypoint_nav final_3D.launch
```

Keep the vehicle stationary until the green line `[1 launch] SẴN SÀNG` appears
(only the first start after switching on needs a short drive by hand, see below),
then use the keys below in the same terminal. `start_scenario_3d.py` runs the
former second launch, `scenario_final_3D.launch`, by itself, in this order:

1. Drivers, EKFs, perception, move_base and the guards start. It waits for
   `NAVIGATION READY` (12 seconds plus a stable-heading window) and names the
   reason every 10 s.
2. It waits until the zero of the IMU heading is known (`[căn hướng] Xong`).
3. It waits up to `rtk_wait` (15 s) for precise RTK, then goes on with ordinary GPS.
4. The scenario starts: GNSS gate and map origin, waypoint control, reports, keyboard.
5. `SẴN SÀNG` appears once the map origin, the LiDAR map and all scenario nodes are there.

- Arguments of the scenario go on the same command line, for example
  `final_3D.launch waypoint_file:=/waypoint_files/other.txt`. A name that neither
  launch knows is reported; roslaunch alone ignores it silently.
- **Ctrl+C stops the robot and ends everything**, also while driving. `q` ends only
  the keyboard node, the robot drives on. `?` shows the keys again.
- If a required scenario node fails, everything stops.
- Do not start `scenario_final_3D.launch` as well: the two copies push each other
  out and everything stops. For the former way with two terminals start
  `final_3D.launch run_scenario:=false` first.

### Heading: only from the IMU

The IMU measures the heading from a zero of its own, which can change whenever it is
switched off. `navsat_transform` needs the angle between that zero and east to lay GNSS on
IMU and wheels. With the constant in `navsat_params.yaml` the GNSS track was turned by
33 degrees on 2026-12-31, after the robot had been switched off and on. `heading_align.py`
therefore finds the angle itself:

- **First start after switching on:** drive about 10 m straight by hand (20-40 m with
  ordinary GPS) when `[căn hướng]` asks for it, then stand still. It compares the track of
  the GNSS positions with the track of IMU and wheels. Alternatively run
  `roslaunch imu_pkg start_calib.launch` first (gyrocompass, 8 minutes standing).
- **Later starts:** the angle is remembered in `~/.ros/warthog_heading_offset.json` until the
  computer restarts, and used at once, also with poor GPS. 30 m with RTK make it finer.
- **While driving** it keeps comparing. If RTK is off by more than 15 degrees after 5 m,
  the zero has changed: everything stops, the new angle is remembered, start again.

`cali_yaw_offset.launch` is not needed for this launch. The heading of the two GNSS
antennas is not used anywhere. `auto_heading:=false` returns to the constant.

Two constants in `final_3D.launch` were measured against RTK: `wheel_distance_scale` (0.98, the
wheels report 2 % too much distance) and `encoder_yaw_scale` (0.89, only for the displayed
`/odometry/encoder`). Measure them again after changing tyres or their pressure.

The map shows the position of the GNSS antenna as the position of the robot (its TF is 0).
From the turns of four drives the antenna is about 0.3 m in front of and 0.32 m to the left
of `base_link`. Way point files hold antenna positions too, so a route driven in the
direction in which it was recorded is not affected; backwards the robot is 0.6 m beside it.

The geographic waypoint layer still needs GNSS initialization; local LiDAR
navigation does not provide saved-map relocalization.

- `l`: begin a new route; only `waypoint_files/points_3D.txt` is replaced.
- Drive manually to each point (at least 1 m apart, one at every corner); stop and press `y` to record a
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

With precise RTK, waypoint/final arrival radii are 3.00/1.50 m. Ordinary
GPS or a subsequent GNSS outage uses a 3 m distance check against the fused
map-EKF pose, including HOME. This is an acceptance tolerance in the estimated
map, not a guarantee of 3 m physical accuracy. LiDAR obstacle and terrain
checks remain active. Starting with no valid GNSS/datum cannot initialize a
geographic route; once initialized, the existing odometry/IMU fallback remains.

Collection and coarse arrival settings are arguments of the scenario; the
controller forwards collection settings into its child launch:

```bash
roslaunch outdoor_waypoint_nav final_3D.launch \
  waypoint_allow_non_rtk:=true \
  waypoint_normal_max_horizontal_stddev_m:=5.0 \
  waypoint_normal_projection_distance_m:=3.0 \
  waypoint_sample_duration_sec:=5.0 \
  degraded_final_arrival_radius_m:=3.0
```

Set `waypoint_allow_non_rtk:=false` to require precise RTK for collection.
After changing collection settings, finish/stop the old collector and restart
the launch before beginning a new route.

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
waypoint k (GPS -> map) -> StraightLinePlanner: straight segment robot -> waypoint
raw LiDAR + wheel/IMU EKF + IMU roll/pitch
  -> campusSensorInterface: deskew, body and echo filter, odom-frame registration
  -> campusTerrainAnalysis
  -> systemLocalPlanner + systemPathFollower   (all obstacle avoidance)
  -> SystemLocalPlanner plugin in move_base
  -> /cmd_vel_raw_obstacle -> command_guard_3d -> /cmd_vel
```

- **Global path is always a straight line** to the next waypoint. No LiDAR data
  is projected to 2D: both costmaps are free (white) and are only published
  because move_base needs them.
- **Obstacle avoidance is the local planner of `system_campus_outdoor.launch`**,
  vendored (`src/vendor/localPlanner.cpp`, `src/vendor/pathFollower.cpp`, see
  THIRD_PARTY.md) with the same parameters except the clearance preference and
  the speed limits below. The plugin
  sends the waypoint to it in odom and returns its velocity, so goal handling,
  the scenario controller and HOME are unchanged.
- **A blocked path never aborts the route.** The robot holds zero and continues
  when a path opens. There is no detour planning: a wall across the straight
  segment is not driven around, so every segment between two waypoints must be
  drivable. Put waypoints at every corner.
- **Continuous motion through waypoints.** Within the arrival radius the next
  goal replaces the current one without a stop.
- **Rounded corners.** From `corner_preview_distance` before a waypoint (twice the
  arrival radius, `send_goals_3D.launch`; 0: off) the goal sender publishes
  `/campus_3d/route_aim`, a point that moves on along the next leg, and the plugin
  sends that to the local planner instead of the goal. Goals, arrival radii,
  skipping and HOME do not change. Corners sharper than 100 degrees are left
  alone: there the robot changes between forward and reverse. Without a fresh aim
  (0.5 s) the robot heads for the goal itself.
- **Straight in the open.** The path library has directions 10 degrees apart, so
  the robot used to alternate between two of them. When the goal is less than
  `direct_goal_angle` off and everything along the straight way is farther than
  `preferred_clearance`, it goes straight to the goal. This path passes the same
  body, rotation and 2 s motion checks; near obstacles nothing changes.
- **Moving obstacles** (off by default, `moving_obstacle_speed:=0.3` turns it on).
  The local planner takes everything as standing still and sees about 5 m. The node
  `moving_obstacle_tracker` finds upright things up to 2.5 m long that move
  faster than 0.3 m/s, up to 16 m around the LiDAR. With that the local planner
  prefers paths that pass clear of where they will be in the next 7 s, and lowers
  the speed when they will meet the robot within 3 s. It never stops the robot and never
  rejects a path for them. Somebody catching up from behind is ignored.
  Without the tracker (crashed, no pose) the planner works as when it is off.
- **LiDAR echoes from the robot itself.** `config/self_occlusion.yaml` lists where
  the body blocks the LiDAR. Points on such rays are echoes; the ones 1.2 m below
  the ground made the road at the front right an obstacle. Measure the
  table again after moving the LiDAR or mounting anything on the lid.
- **Waypoints occupied by an obstacle** are skipped when the robot has driven
  past them (within 4 m; 1 m before that when it is over 1 m to the side), or after 15 s without progress within 3.5 m. This is
  only allowed while `command_guard_3d` reports `tracking`, and never for the
  last waypoint.

The arrival radius cuts corners: the robot passes a corner waypoint within the
arrival radius (3 m), in simulation 1-2.9 m beside it. Where that is too much,
add a waypoint or lower `waypoint_arrival_radius_m`; the rounding follows it.

The former `CampusLocalPlanner`, `TerrainLayer` and `config/planner_3d.yaml` are
still in the package but no launch file uses them.

## Settings and diagnostics

| `final_3D.launch` argument | Default | Meaning |
|---|---|---|
| `run_scenario` | true | `false`: does not start `scenario_final_3D.launch`, for a second terminal |
| `rtk_wait` | 15.0 | longest wait for precise RTK before the map origin is taken (s); `0`: none |
| `auto_heading` | true | finds the zero of the IMU heading itself; `false`: constant `yaw_offset` of `navsat_params.yaml` |
| `fused_sigma_factor` | 10 | how little ordinary GPS (not precise RTK) counts against wheels and IMU: it pulls the position within about 100 s; `1`: 10 s |
| `max_speed`, `max_yaw_rate` | 1.00, 0.80 | speed limits (m/s, rad/s); the heading jump lock of `localization_guard_3d` scales with `max_yaw_rate` |
| `arc_yaw_rate` | 0.50 | the yaw rate the real robot reaches; sets the speed in bends and the motion assumed by the collision checks |
| `arc_drive_angle` | 1.0 | drives while turning up to this heading error (rad); `0`: turns on the spot |
| `near_obstacle_speed` | 0.5 | speed when the path passes close to obstacles (from 0.8 m clearance down); never stops the robot; `0`: off |
| `moving_obstacle_speed` | 0.0 | slowest speed for people and cyclists who are going to meet the robot, never stops it; suggested 0.3; `0`: everything about moving obstacles is off |
| `moving_obstacle_dodge` | true | with the setting above: also turns aside early for somebody coming towards the robot; `false`: only slows down |
| `max_decel` | 1.5 | braking for a blocked path or that limit (m/s2); bends use `max_accel` |
| `max_accel`, `max_yaw_accel` | 0.50, 1.50 | ramps, same as AEDE |
| `two_way_drive` | true | `false`: never drive backwards |
| `footprint_safety_margin` | 0.0 | forbidden band around the body (m) |
| `preferred_clearance`, `clearance_weight` | 0.6, 0.9 | soft preference for distance, never stops the robot |
| `direct_goal_angle` | 20 | goes straight to a goal this close to the driving direction (degrees) when the way is clear; `0`: off |
| `lidar_min_range` | 1.2 | must equal `min_distance` of rslidar_sdk |

`lidar_x/y/z`, `command_output_enabled`, `launch_rviz` and the sensor/localization
startup flags are also available. Sensor extrinsics must match the real robot;
use `publish_sensor_extrinsics:=false` if the robot already provides these TFs.

```bash
rostopic echo /campus_3d/local_planner/status
rostopic echo /move_base/SystemLocalPlanner/status
rostopic echo /command_guard_3d/status
rostopic echo /campus_3d/moving_obstacles     # with moving_obstacle_speed > 0
rostopic hz /campus_3d/registered_scan
rostopic hz /campus_3d/terrain_map
rosparam get /move_base/base_local_planner
```

RViz shows `/move_base/NavfnROS/plan` (straight line), `/campus_3d/path` (what
the robot follows), the swept body along it, and `/campus_3d/terrain_map`.
`Collision Points` is available but off.

The forward speed in a bend follows from `arc_yaw_rate`, so the robot stays on
the checked arc. `max_yaw_rate` only limits the command: the wheels need more than
the wanted rate to overcome scrubbing. Raising `arc_yaw_rate` with it made the
robot touch obstacles in narrow places in simulation. Where an arc does not fit between obstacles it turns on the
spot first.

Limits: with zero margin the body can pass obstacles, including people, within
a few centimetres. After a change of turning direction the real robot follows the new
command only 1-2 s later (scrubbing wheels), so it can graze the entrance of a
narrow passage behind a corner: 1 of 13 simulated passages, 2.4 m wide. The LiDAR reports nothing closer than 1.2 m; obstacles there
are remembered while the robot drives past (at most 20 s) and for about 5 s
once it stands still, then the robot drives on. Someone standing right in front
of the bumper is therefore forgotten; a smaller `min_distance` in rslidar_sdk (and
the same `lidar_min_range` here) removes this blind zone. Sides that were never visible are unknown. In simulation
HOME with `two_way_drive:=false` grazed a 0.6 m high box by 2 cm this way; the
default two-way mode did not touch it. Unobserved ground is not blocked, so holes,
drop-offs, water and overhangs are not guaranteed to be detected.

### Data of a drive with moving obstacles

Every drive is recorded in `outdoor_waypoint_nav/results/3D/run_<date>_<time>`
(`record_data`, on by default). With `moving_obstacle_speed` > 0 it also contains

- `moving_encounters.csv`: one line per person met: kind (`head_on`, `crossing`,
  `same_way`), distance when first seen, smallest gap to the body, speed at that
  moment, lowest speed, seconds slowed down, how far the path led aside;
- `moving_obstacles.csv`: each of them at each scan, with the pose, speed,
  command, path and speed limit of the robot;
- `/campus_3d/moving_obstacle_points` in the bag: what the tracker looked at, to
  run it again with other settings.

The LiDAR sees nothing closer than 1.2 m, so a gap below about 0.4 m is not
measured: `last_gap` with a positive `last_closing_speed` means that it became
smaller than written. The outline is a circle, so for a cyclist passing sideways
the real gap is larger. Walk behind the robot, not beside it, during such a test:
a companion counts as a moving obstacle.

## Validation

```bash
catkin_make run_tests_warthog_campus_navigation
catkin_test_results build/test_results/warthog_campus_navigation
```

The core tests cover primitive loading, flat ground, body width, swept corners,
slope, cross-slope, unknown-ground policy, obstacle paths, enclosure and fixed
vehicle size. Hardware-free ROS checks are described by the integration test
script in `test/`; they must run against an isolated ROS master and cannot
certify real hardware behavior. `system_footprint_test` covers the vendored local
planner. `Campus.PlansAroundObstacle` in `campus_core_test` currently fails; it
tests the former planner, which is no longer used.

```bash
source /home/cuong/warthog/devel/setup.bash
python3 /home/cuong/warthog/src/warthog_campus_navigation/test/run_integration.py
```

`test/route_simulation.py <scene>` drives a route through the real nodes in a
closed loop: ray-cast LiDAR (`--echo` adds the echoes of the real one) and a robot
that turns as sluggishly as in the logs. It prints time, turning, speed drops and
the clearance to the obstacles; run two or three at the same time at most, or
the nodes get too little CPU.

`test/launch_simulation.py <case>` types the launch command into a simulated terminal
and drives the route with the keys, with the real EKFs, navsat, guards and scenario.
Its cases cover the heading of the IMU, late, poor or missing sensors, Ctrl+C, a closed terminal and failing nodes;
`--mode two` uses two terminals and `--mode together` starts both without waiting.

The integration script starts its own localhost master, disables all hardware
drivers, publishes only to a private test velocity topic, supplies synthetic
LiDAR/IMU/odometry/GNSS, and uses a temporary waypoint file. It checks the full
perception-to-command path, loss of LiDAR, GNSS outage, obstacle clearing,
emergency stop, enable/disable, action cancellation, three geographic waypoints
and HOME. It shuts down only its own process groups on exit.
