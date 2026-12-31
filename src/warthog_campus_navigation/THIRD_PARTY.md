The new package reuses material from the local checkout of
`bonx771/autonomous_exploration_development_environment`:

- `src/vendor/terrainAnalysis.cpp`: `terrain_analysis/src/terrainAnalysis.cpp`.
- `src/vendor/terrainAnalysisExt.cpp`: `terrain_analysis_ext/src/terrainAnalysisExt.cpp`.
- `src/vendor/campus_sensor_interface.cpp`: `velicle_outdoor/src/outdoorSensorInterface.cpp`.
- `src/vendor/localPlanner.cpp`, `src/vendor/pathFollower.cpp`, `include/.../system_planner/*.h`,
  `test/footprint_test.cpp`: the same files of `local_planner`, with include paths adapted.
  Local changes, with tests: the 4 s limit for hidden obstacles only counts while
  the robot stands still (20 s in any case) and also covers people who step into
  the blind zone; driving while turning; speed limit beside obstacles; separate
  braking deceleration; bounded planning time when everything is blocked;
  straight path to a nearly aligned goal when the way is clear; separate yaw rate
  for the speed in bends (`arcYawRate`); moving obstacles (`moving_obstacles.h`,
  `movingObstacleSpeed`, `movingObstacleDodge`) lower the speed and the score of
  paths that meet them.
- `paths/*`: `local_planner/paths`, the original 343 campus motion primitives and correspondences.

The source package manifests declare BSD licensing. The terrain analysis and
local planner packages identify Ji Zhang (zhangji@cmu.edu) as maintainer. Original
source comments are retained. The upstream project is documented at
https://www.cmu-exploration.com and the checkout's remote is
https://github.com/bonx771/autonomous_exploration_development_environment.git.

Local changes to the vendored sensor interface add a body-box self-filter. The
echo filter (`config/self_occlusion.yaml`) and the separate topic for the pose of
a scan are the same as in the upstream checkout.
The terrain executables publish in `odom` to match their actual input frame.
`campus_core.cpp` and `campus_local_planner.cpp` integrate the campus primitive
library, angular search, scale/range fallback and lookahead control with ROS
navigation. They replace the small-robot correspondence lookup with a fixed
Warthog swept footprint and add terrain costs, freshness and inclination checks.
The new implementation is an adaptation, not a bit-identical TEB replacement
or an unchanged build of upstream `localPlanner` / `pathFollower`.
