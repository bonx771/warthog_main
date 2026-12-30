cmake_minimum_required(VERSION 3.0.2)
project(warthog_campus_navigation)
add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp rospy roslib nav_core costmap_2d pluginlib
  geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs visualization_msgs tf tf2 tf2_ros tf2_geometry_msgs
  pcl_ros pcl_conversions)
find_package(PCL REQUIRED COMPONENTS common filters)
catkin_package(INCLUDE_DIRS include LIBRARIES warthog_campus_plugins
  CATKIN_DEPENDS roscpp nav_core costmap_2d pluginlib geometry_msgs nav_msgs sensor_msgs
  tf2 tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions)
# A whitelisted second devel space with the SAME source root shadows the
# underlay's libexec lookup (roslib first_matching_workspace_only). Expose only
# the reused packages' libexec directories in the NEW space; never write to
# the underlay. This is needed for move_base/gps_waypoint/EKF discovery.
foreach(legacy_package move_base outdoor_waypoint_nav robot_localization gps_pkg imu_pkg rslidar_sdk)
  if(NOT EXISTS "${CATKIN_DEVEL_PREFIX}/lib/${legacy_package}")
    foreach(prefix ${CMAKE_PREFIX_PATH})
      if(NOT "${prefix}" STREQUAL "${CATKIN_DEVEL_PREFIX}" AND IS_DIRECTORY "${prefix}/lib/${legacy_package}")
        file(MAKE_DIRECTORY "${CATKIN_DEVEL_PREFIX}/lib")
        execute_process(COMMAND ${CMAKE_COMMAND} -E create_symlink
          "${prefix}/lib/${legacy_package}" "${CATKIN_DEVEL_PREFIX}/lib/${legacy_package}"
          RESULT_VARIABLE link_result)
        if(NOT link_result EQUAL 0)
          message(FATAL_ERROR "Cannot expose existing ${legacy_package} in the new devel space")
        endif()
        break()
      endif()
    endforeach()
  endif()
endforeach()
include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
add_library(warthog_campus_core src/campus_core.cpp)
set_target_properties(warthog_campus_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(warthog_campus_plugins SHARED src/campus_local_planner.cpp src/terrain_layer.cpp
  src/straight_line_planner.cpp src/system_local_planner.cpp src/free_space_layer.cpp)
target_link_libraries(warthog_campus_plugins warthog_campus_core ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_executable(campusSensorInterface src/vendor/campus_sensor_interface.cpp)
add_executable(campusTerrainAnalysis src/vendor/terrainAnalysis.cpp)
add_executable(campusTerrainAnalysisExt src/vendor/terrainAnalysisExt.cpp)
add_executable(systemLocalPlanner src/vendor/localPlanner.cpp)
add_executable(systemPathFollower src/vendor/pathFollower.cpp)
foreach(node campusSensorInterface campusTerrainAnalysis campusTerrainAnalysisExt
    systemLocalPlanner systemPathFollower)
  target_link_libraries(${node} ${catkin_LIBRARIES} ${PCL_LIBRARIES})
endforeach()
# Per-scan loops over the whole terrain grid: keep them fast in Debug builds too.
target_compile_options(campusTerrainAnalysis PRIVATE -O2)
target_compile_options(campusTerrainAnalysisExt PRIVATE -O2)
# Same optimization as the original package, which forces a Release build.
# Upstream code; -Wextra noise about it is not useful here.
target_compile_options(systemLocalPlanner PRIVATE -O3 -Wno-sign-compare -Wno-unused-parameter)
target_compile_options(systemPathFollower PRIVATE -O3 -Wno-sign-compare)
catkin_install_python(PROGRAMS scripts/command_guard_3d.py scripts/joy_launch_control_3d.py
  scripts/collect_gps_waypoints_3d.py scripts/run_recorder_3d.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS warthog_campus_core warthog_campus_plugins campusSensorInterface
  campusTerrainAnalysis campusTerrainAnalysisExt systemLocalPlanner systemPathFollower
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config paths DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES plugins.xml README.md THIRD_PARTY.md VALIDATION.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(campus_core_test test/campus_core_test.cpp)
  if(TARGET campus_core_test)
    target_link_libraries(campus_core_test warthog_campus_core)
    target_compile_definitions(campus_core_test PRIVATE CAMPUS_PATH_FILE="${CMAKE_CURRENT_SOURCE_DIR}/paths/paths.ply")
  endif()
  catkin_add_gtest(system_footprint_test test/footprint_test.cpp)
  if(TARGET system_footprint_test)
    target_compile_options(system_footprint_test PRIVATE -O2)
    target_compile_definitions(system_footprint_test PRIVATE PATH_FOLDER="${CMAKE_CURRENT_SOURCE_DIR}/paths")
  endif()
endif()
