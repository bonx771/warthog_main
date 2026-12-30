#include <ros/ros.h>
#include <ros/package.h>
#include <fstream>
#include <utility>
#include <vector>
#include <algorithm>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <robot_localization/navsat_conversions.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/GetPlan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/NavSatStatus.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int32.h>
#include <visualization_msgs/Marker.h>
#include <tf/transform_listener.h>
#include <cctype>
#include <math.h>
#include <limits>
#include <memory>
#include <outdoor_waypoint_nav/route_aim.h>




// initialize variables

typedef actionlib::SimpleActionClient <move_base_msgs::MoveBaseAction>
MoveBaseClient; //create a type definition for a client called MoveBaseClient

std::vector <std::pair<double, double>> waypointVect;
std::vector<std::pair < double, double> > ::iterator iter; //init. iterator
geometry_msgs::PointStamped map_point, map_next;
int count = 0, waypointCount = 0, wait_count = 0;
double numWaypoints = 0;
double latiGoal, longiGoal, latiNext, longiNext;
std::string utm_zone;
std::string path_local, path_abs, goal_frame, waypoint_marker_frame, waypoint_marker_topic;
double waypoint_marker_scale = 0.7;
double waypoint_marker_activation_radius = 0.675;
double max_waypoint_goal_yaw_delta = 0.60;
double waypoint_heading_preview_radius = 1.0;
bool waypoint_goal_heading_enabled = true;
double waypoint_advance_radius = 0.0;
bool oscillation_recovery_enabled = true;
int oscillation_recovery_max_attempts = 2;
double oscillation_recovery_reverse_distance = 1.0;
double oscillation_recovery_turn_angle_deg = 90.0;
double oscillation_recovery_forward_distance = 1.5;
double oscillation_recovery_linear_speed = 0.30;
double oscillation_recovery_angular_speed = 0.45;
sensor_msgs::LaserScan latest_recovery_scan;
bool have_recovery_scan = false;
ros::Time latest_recovery_scan_received_at(0);
bool safety_replan_enabled = true;
bool safety_replan_requested = false;
std::string safety_replan_topic = "/outdoor_waypoint_nav/replan_requested";
double safety_replan_cooldown = 0.0;
ros::Time last_safety_replan_time(0);
bool auto_replan_current_goal_enabled = false;
double auto_replan_current_goal_interval = 1.5;
ros::Time last_auto_replan_time(0);
std::string preferred_avoidance_turn_topic = "/outdoor_waypoint_nav/preferred_avoidance_turn_direction";
double preferred_avoidance_turn_deadband_deg = 8.0;
double preferred_avoidance_turn_sign = 1.0;
std::string waypoint_cmd_topic = "/cmd_vel";
std::string waypoint_pre_align_cmd_topic = "/cmd_vel";
bool waypoint_pre_align_enabled = false;
double waypoint_pre_align_angle_threshold = 0.35;
double waypoint_pre_align_min_goal_distance = 0.80;
double waypoint_pre_align_exit_angle_threshold = 0.52;
double waypoint_pre_align_angular_kp = 0.45;
double waypoint_pre_align_min_angular_speed = 0.20;
double waypoint_pre_align_max_angular_speed = 0.30;
double waypoint_pre_align_timeout = 20.0;
double waypoint_pre_align_min_scan_clearance = 0.0;
double waypoint_pre_align_scan_timeout = 0.5;
bool return_to_start_enabled = true;
bool reverse_waypoint_order = false;
bool return_heading_pid_enabled = true;
double return_heading_pid_kp = 1.4;
double return_heading_pid_ki = 0.02;
double return_heading_pid_kd = 0.08;
double return_heading_pid_tolerance_deg = 5.0;
double return_heading_pid_max_angular_speed = 0.8;
double return_heading_pid_min_angular_speed = 0.12;
double return_heading_pid_integral_limit = 1.0;
double return_heading_pid_settle_time = 0.4;
double return_heading_pid_timeout = 12.0;
bool direct_waypoint_drive_enabled = false;
double direct_waypoint_goal_tolerance = 0.10;
double direct_waypoint_final_goal_tolerance = 0.10;
double direct_waypoint_cruise_speed = 0.45;
double direct_waypoint_min_speed = 0.12;
double direct_waypoint_slow_radius = 2.0;
double direct_waypoint_angular_kp = 1.25;
double direct_waypoint_max_angular_speed = 0.60;
double direct_waypoint_min_turn_speed = 0.16;
double direct_waypoint_in_place_angle_threshold = 1.55;
double direct_waypoint_progress_timeout = 20.0;
double direct_waypoint_progress_epsilon = 0.05;
double direct_waypoint_control_frequency = 20.0;
double direct_waypoint_near_goal_heading_radius = 0.0;
double direct_waypoint_near_goal_max_speed = 0.08;
double direct_waypoint_near_goal_max_angular_speed = 0.15;
bool rtk_arrival_enabled = false;
bool degraded_gnss_arrival_enabled = false;
std::string rtk_fix_topic = "/outdoor_waypoint_nav/gps/fix_selected";
double rtk_arrival_radius = 0.10;
double rtk_final_arrival_radius = 0.10;
double rtk_arrival_hold_time = 1.0;
double rtk_fix_timeout = 1.0;
double rtk_max_horizontal_stddev = 0.20;
double rtk_initial_fix_wait_timeout = 10.0;
double rtk_goal_retry_delay = 1.0;
// Dense routes (3D flow only; all off by default, so other launches keep their
// behavior). An intermediate goal is replaced while driving instead of being
// cancelled, and a waypoint covered by an obstacle does not hold the route.
bool smooth_waypoint_transition = false;
// Aim that moves around the corners of the route, for the local planner only.
std::string corner_aim_topic;
double corner_preview_distance = 0.0;
double skip_passed_waypoint_distance = 0.0;
double skip_blocked_waypoint_timeout = 0.0;
double skip_blocked_waypoint_distance = 3.5;
// Time only counts as "blocked" while this status is "tracking": an emergency
// stop, an operator stop or missing sensor data must never skip a waypoint.
std::string skip_blocked_status_topic;
bool motion_allowed = false;

void motionStatusCB(const std_msgs::String::ConstPtr& msg)
{
    motion_allowed = msg->data == "tracking";
}

bool navigation_failure_retry_enabled = false;
double navigation_failure_retry_delay = 1.0;
int navigation_failure_max_retries = 0;
double move_base_reconnect_timeout = 30.0;
double move_base_reconnect_poll_interval = 0.25;
bool virtual_subgoal_enabled = false;
double virtual_subgoal_max_distance = 100.0;
double virtual_subgoal_costmap_margin = 15.0;
bool blocked_waypoint_proxy_enabled = false;
bool proactive_waypoint_proxy_enabled = false;
int blocked_waypoint_proxy_after_retries = 1;
double blocked_waypoint_proxy_min_radius = 1.15;
double blocked_waypoint_proxy_max_radius = 1.40;
double blocked_waypoint_proxy_radius_step = 0.25;
int blocked_waypoint_proxy_angular_samples = 12;
int blocked_waypoint_proxy_max_candidates_per_retry = 6;
std::string make_plan_service = "/move_base/make_plan";
double make_plan_service_wait_timeout = 1.0;
std::string global_costmap_topic = "/move_base/global_costmap/costmap";
double global_costmap_timeout = 1.5;
int proactive_proxy_max_cost = 10;
nav_msgs::OccupancyGrid latest_global_costmap;
bool have_latest_global_costmap = false;
ros::Time latest_global_costmap_received_at(0);
sensor_msgs::NavSatFix latest_rtk_fix;
bool have_latest_rtk_fix = false;
ros::Time latest_rtk_fix_received_at(0);
ros::Time rtk_arrival_started_at(0);

enum ProactiveProxyResult
{
    PROACTIVE_MAP_UNAVAILABLE,
    PROACTIVE_ORIGINAL_FREE,
    PROACTIVE_PROXY_FOUND,
    PROACTIVE_BLOCKED_NO_PROXY
};

void globalCostmapCB(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{
    latest_global_costmap = *msg;
    have_latest_global_costmap = true;
    latest_global_costmap_received_at = ros::Time::now();
}


int countWaypointsInFile(std::string path_local)
{
    path_abs = ros::package::getPath("outdoor_waypoint_nav") + path_local;
    std::ifstream fileCount(path_abs.c_str());
    if(fileCount.is_open())
    {
        double lati = 0;
        while(!fileCount.eof())
        {
            fileCount >> lati;
            ++count;
        }
        count = count - 1;
        numWaypoints = count / 2;
        ROS_INFO("%.0f GPS waypoints were read", numWaypoints);
        fileCount.close();
    }
    else
    {
        std::cout << "Unable to open waypoint file" << std::endl;
        ROS_ERROR("Unable to open waypoint file");
    }
    return numWaypoints;
}

std::vector <std::pair<double, double>> getWaypoints(std::string path_local)
{
    double lati = 0, longi = 0;

    path_abs = ros::package::getPath("outdoor_waypoint_nav") + path_local;
    std::ifstream fileRead(path_abs.c_str());
    for(int i = 0; i < numWaypoints; i++)
    {
        fileRead >> lati;
        fileRead >> longi;
        waypointVect.push_back(std::make_pair(lati, longi));
    }
    fileRead.close();

    //Outputting vector
    ROS_INFO("The following GPS Waypoints have been set:");
    for(std::vector < std::pair < double, double >> ::iterator iterDisp = waypointVect.begin(); iterDisp != waypointVect.end();
    iterDisp++)
    {
        ROS_INFO("%.9g %.9g", iterDisp->first, iterDisp->second);
    }
    return waypointVect;
}

geometry_msgs::PointStamped latLongtoUTM(double lati_input, double longi_input)
{
    double utm_x = 0, utm_y = 0;
    geometry_msgs::PointStamped UTM_point_output;

    //convert lat/long to utm
    RobotLocalization::NavsatConversions::LLtoUTM(lati_input, longi_input, utm_y, utm_x, utm_zone);

    //Construct UTM_point and map_point geometry messages
    UTM_point_output.header.frame_id = "utm";
    UTM_point_output.header.stamp = ros::Time(0);
    UTM_point_output.point.x = utm_x;
    UTM_point_output.point.y = utm_y;
    UTM_point_output.point.z = 0;

    return UTM_point_output;
}

void rtkFixCB(const sensor_msgs::NavSatFix::ConstPtr& fix_msg)
{
    latest_rtk_fix = *fix_msg;
    latest_rtk_fix_received_at = ros::Time::now();
    have_latest_rtk_fix = true;
}

bool latestGnssFixIsUsable(std::string& reason)
{
    if(!have_latest_rtk_fix)
    {
        reason = "no GNSS fix received";
        return false;
    }

    if(latest_rtk_fix.status.status < sensor_msgs::NavSatStatus::STATUS_FIX)
    {
        reason = "GNSS receiver reports NO_FIX";
        return false;
    }

    if(!std::isfinite(latest_rtk_fix.latitude) ||
       !std::isfinite(latest_rtk_fix.longitude) ||
       latest_rtk_fix.latitude < -90.0 || latest_rtk_fix.latitude > 90.0 ||
       latest_rtk_fix.longitude < -180.0 || latest_rtk_fix.longitude > 180.0)
    {
        reason = "GNSS latitude/longitude is invalid";
        return false;
    }

    if(rtk_fix_timeout > 0.0 &&
       (ros::Time::now() - latest_rtk_fix_received_at).toSec() > rtk_fix_timeout)
    {
        reason = "GNSS fix is stale";
        return false;
    }

    reason.clear();
    return true;
}

bool latestRtkFixIsUsable(std::string& reason)
{
    if(!latestGnssFixIsUsable(reason))
    {
        return false;
    }

    // This driver reports RTK FLOAT/FIXED as GBAS. Covariance below then
    // distinguishes centimetre-level RTK FIXED from the 1 m FLOAT floor.
    if(latest_rtk_fix.status.status < sensor_msgs::NavSatStatus::STATUS_GBAS_FIX)
    {
        reason = "NavSatFix status is not RTK (GBAS)";
        return false;
    }

    if(rtk_max_horizontal_stddev > 0.0)
    {
        if(latest_rtk_fix.position_covariance_type == sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN)
        {
            reason = "RTK horizontal covariance is unknown";
            return false;
        }

        const double covariance_x = latest_rtk_fix.position_covariance[0];
        const double covariance_y = latest_rtk_fix.position_covariance[4];
        if(!std::isfinite(covariance_x) || !std::isfinite(covariance_y) ||
           covariance_x < 0.0 || covariance_y < 0.0)
        {
            reason = "RTK horizontal covariance is invalid";
            return false;
        }

        const double horizontal_stddev = std::sqrt(std::max(covariance_x, covariance_y));
        if(horizontal_stddev > rtk_max_horizontal_stddev)
        {
            reason = "RTK horizontal covariance is above the configured limit";
            return false;
        }
    }

    reason.clear();
    return true;
}

bool latestArrivalFixIsUsable(std::string& reason, bool& precise_rtk)
{
    std::string rtk_reason;
    if(latestRtkFixIsUsable(rtk_reason))
    {
        precise_rtk = true;
        reason.clear();
        return true;
    }

    precise_rtk = false;
    if(!degraded_gnss_arrival_enabled)
    {
        reason = rtk_reason;
        return false;
    }

    std::string gnss_reason;
    if(!latestGnssFixIsUsable(gnss_reason))
    {
        reason = gnss_reason;
        return false;
    }

    reason = rtk_reason;
    return true;
}

bool getRtkDistanceToGoal(
    double goal_latitude,
    double goal_longitude,
    double& distance)
{
    std::string invalid_reason;
    bool precise_rtk = false;
    if(!latestArrivalFixIsUsable(invalid_reason, precise_rtk))
    {
        ROS_WARN_THROTTLE(2.0, "GNSS arrival check unavailable: %s.", invalid_reason.c_str());
        return false;
    }
    if(!precise_rtk)
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Using RTK FLOAT/GPS-normal waypoint arrival because precise RTK is unavailable: %s.",
            invalid_reason.c_str());
    }

    double goal_northing = 0.0;
    double goal_easting = 0.0;
    double current_northing = 0.0;
    double current_easting = 0.0;
    std::string goal_zone;
    std::string current_zone;

    RobotLocalization::NavsatConversions::LLtoUTM(
        goal_latitude,
        goal_longitude,
        goal_northing,
        goal_easting,
        goal_zone);
    RobotLocalization::NavsatConversions::LLtoUTM(
        latest_rtk_fix.latitude,
        latest_rtk_fix.longitude,
        current_northing,
        current_easting,
        current_zone);

    if(goal_zone != current_zone)
    {
        ROS_ERROR_THROTTLE(
            2.0,
            "Cannot compare RTK waypoint distance across UTM zones: goal=%s current=%s.",
            goal_zone.c_str(),
            current_zone.c_str());
        return false;
    }

    distance = std::hypot(
        current_easting - goal_easting,
        current_northing - goal_northing);
    return std::isfinite(distance);
}

void resetRtkArrivalWindow()
{
    rtk_arrival_started_at = ros::Time(0);
}

double rtkArrivalRadiusForWaypoint(int waypoint_index, int total_waypoints)
{
    const bool final_waypoint = waypoint_index >= total_waypoints;
    return final_waypoint ? rtk_final_arrival_radius : rtk_arrival_radius;
}

bool rtkArrivalConfirmed(
    double goal_latitude,
    double goal_longitude,
    int waypoint_index,
    int total_waypoints)
{
    if(!rtk_arrival_enabled)
    {
        return false;
    }

    const double active_arrival_radius =
        rtkArrivalRadiusForWaypoint(waypoint_index, total_waypoints);

    double distance = 0.0;
    if(!getRtkDistanceToGoal(goal_latitude, goal_longitude, distance))
    {
        resetRtkArrivalWindow();
        return false;
    }

    ROS_INFO_THROTTLE(
        1.0,
        "Waypoint %d/%d GNSS distance: %.3f m (arrival <= %.3f m).",
        waypoint_index,
        total_waypoints,
        distance,
        active_arrival_radius);

    if(distance > active_arrival_radius)
    {
        resetRtkArrivalWindow();
        return false;
    }

    const ros::Time now = ros::Time::now();
    if(rtk_arrival_started_at.isZero())
    {
        rtk_arrival_started_at = now;
        ROS_INFO(
            "Waypoint %d/%d entered GNSS arrival radius: %.3f m <= %.3f m.",
            waypoint_index,
            total_waypoints,
            distance,
            active_arrival_radius);
    }

    if(rtk_arrival_hold_time > 0.0 &&
       (now - rtk_arrival_started_at).toSec() < rtk_arrival_hold_time)
    {
        return false;
    }

    ROS_INFO(
        "Waypoint %d/%d confirmed reached by GNSS: %.3f m <= %.3f m for %.2f s.",
        waypoint_index,
        total_waypoints,
        distance,
        active_arrival_radius,
        std::max(0.0, rtk_arrival_hold_time));
    return true;
}

bool resolveWaypointGoalPoint(
    tf::TransformListener& listener,
    std::size_t waypoint_index,
    double latitude,
    double longitude,
    geometry_msgs::PointStamped& goal_point)
{
    // Latitude/longitude is the authoritative waypoint.  The collector uses
    // this same UTM -> map conversion for the red RViz marker, so move_base
    // receives the point that was collected instead of a session-local odom
    // coordinate that can move when map -> odom is corrected.
    const geometry_msgs::PointStamped utm_point = latLongtoUTM(latitude, longitude);
    try
    {
        listener.waitForTransform(
            goal_frame,
            utm_point.header.frame_id,
            ros::Time(0),
            ros::Duration(3.0));
        listener.transformPoint(goal_frame, utm_point, goal_point);
    }
    catch(tf::TransformException& ex)
    {
        ROS_ERROR(
            "Cannot transform waypoint %zu from UTM into %s: %s",
            waypoint_index + 1,
            goal_frame.c_str(),
            ex.what());
        return false;
    }

    if(!std::isfinite(goal_point.point.x) || !std::isfinite(goal_point.point.y))
    {
        ROS_ERROR(
            "Waypoint %zu latitude/longitude produced an invalid goal in %s.",
            waypoint_index + 1,
            goal_frame.c_str());
        return false;
    }
    return true;
}

double normalizeAngle(double angle)
{
    while(angle > M_PI)
    {
        angle -= (2.0 * M_PI);
    }

    while(angle < -M_PI)
    {
        angle += (2.0 * M_PI);
    }

    return angle;
}

double clampDouble(double value, double min_value, double max_value)
{
    return std::max(min_value, std::min(max_value, value));
}

bool scanReadingIsUsable(const sensor_msgs::LaserScan& scan, float range)
{
    return std::isfinite(range) && range >= scan.range_min && range <= scan.range_max;
}

void scanCB(const sensor_msgs::LaserScan::ConstPtr& scan_msg)
{
    latest_recovery_scan = *scan_msg;
    have_recovery_scan = true;
    latest_recovery_scan_received_at = ros::Time::now();
}

bool coarseTurnClearanceAvailable()
{
    if(waypoint_pre_align_min_scan_clearance <= 0.0)
    {
        return true;
    }

    if(!have_recovery_scan)
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Skipping coarse waypoint turn because no LiDAR scan is available.");
        return false;
    }

    if(waypoint_pre_align_scan_timeout > 0.0 &&
       !latest_recovery_scan_received_at.isZero() &&
       (ros::Time::now() - latest_recovery_scan_received_at).toSec() >
           waypoint_pre_align_scan_timeout)
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Stopping coarse waypoint turn because the LiDAR scan is stale.");
        return false;
    }

    double minimum_range = std::numeric_limits<double>::infinity();
    for(std::size_t i = 0; i < latest_recovery_scan.ranges.size(); ++i)
    {
        const float range = latest_recovery_scan.ranges[i];
        if(scanReadingIsUsable(latest_recovery_scan, range))
        {
            minimum_range = std::min(minimum_range, static_cast<double>(range));
        }
    }

    if(std::isfinite(minimum_range) &&
       minimum_range < waypoint_pre_align_min_scan_clearance)
    {
        ROS_WARN_THROTTLE(
            1.0,
            "Stopping coarse waypoint turn: nearest LiDAR obstacle %.2fm is inside the %.2fm rotation clearance.",
            minimum_range,
            waypoint_pre_align_min_scan_clearance);
        return false;
    }

    return true;
}

void safetyReplanCB(const std_msgs::Bool::ConstPtr& request_msg)
{
    if(request_msg->data)
    {
        safety_replan_requested = true;
    }
}

bool consumeSafetyReplanRequest()
{
    if(!safety_replan_enabled || !safety_replan_requested)
    {
        return false;
    }

    const ros::Time now = ros::Time::now();
    if(safety_replan_cooldown > 0.0 &&
       last_safety_replan_time.toSec() > 0.0 &&
       (now - last_safety_replan_time).toSec() < safety_replan_cooldown)
    {
        safety_replan_requested = false;
        return false;
    }

    safety_replan_requested = false;
    last_safety_replan_time = now;
    return true;
}

bool shouldAutoReplanCurrentGoal()
{
    if(!auto_replan_current_goal_enabled || auto_replan_current_goal_interval <= 0.0)
    {
        return false;
    }

    const ros::Time now = ros::Time::now();
    if(last_auto_replan_time.toSec() <= 0.0)
    {
        last_auto_replan_time = now;
        return false;
    }

    if((now - last_auto_replan_time).toSec() < auto_replan_current_goal_interval)
    {
        return false;
    }

    last_auto_replan_time = now;
    return true;
}

bool chooseRecoveryTurnDirection(double& turn_direction)
{
    if(!have_recovery_scan)
    {
        turn_direction = 1.0;
        return false;
    }

    double left_clearance = 0.0;
    double right_clearance = 0.0;
    int left_count = 0;
    int right_count = 0;

    for(std::size_t i = 0; i < latest_recovery_scan.ranges.size(); ++i)
    {
        const float range = latest_recovery_scan.ranges[i];
        if(!scanReadingIsUsable(latest_recovery_scan, range))
        {
            continue;
        }

        const double angle =
            normalizeAngle(latest_recovery_scan.angle_min + (static_cast<double>(i) * latest_recovery_scan.angle_increment));
        if(std::fabs(angle) > (M_PI / 2.0))
        {
            continue;
        }

        if(angle >= 0.0)
        {
            left_clearance += range;
            left_count++;
        }
        else
        {
            right_clearance += range;
            right_count++;
        }
    }

    const double left_metric = (left_count > 0) ? (left_clearance / left_count) : 0.0;
    const double right_metric = (right_count > 0) ? (right_clearance / right_count) : 0.0;
    turn_direction = (left_metric >= right_metric) ? 1.0 : -1.0;
    return (left_count > 0 || right_count > 0);
}

bool tryGetRobotYawInFrame(
    tf::TransformListener& listener,
    const std::string& target_frame,
    double& yaw)
{
    tf::StampedTransform transform;

    try
    {
        listener.lookupTransform(target_frame, "base_link", ros::Time(0), transform);
        yaw = tf::getYaw(transform.getRotation());
        return true;
    }
    catch (tf::TransformException& ex)
    {
        ROS_WARN_THROTTLE(2.0, "Unable to get robot yaw for waypoint goal orientation: %s", ex.what());
        return false;
    }
}

move_base_msgs::MoveBaseGoal buildGoal(
    bool have_prev_point,
    geometry_msgs::PointStamped map_prev,
    geometry_msgs::PointStamped map_point,
    bool have_next_point,
    geometry_msgs::PointStamped map_next,
    bool last_point,
    bool use_preview_heading,
    bool have_current_yaw,
    double current_yaw)
{
    move_base_msgs::MoveBaseGoal goal;

    //Specify what frame we want the goal to be published in
    goal.target_pose.header.frame_id = goal_frame;
    goal.target_pose.header.stamp = ros::Time::now();

    // Specify x and y goal
    goal.target_pose.pose.position.x = map_point.point.x; //specify x goal
    goal.target_pose.pose.position.y = map_point.point.y; //specify y goal

    // Obstacle navigation accepts waypoints by RTK position only.  Supplying
    // the current yaw keeps the MoveBase goal valid without asking the robot
    // to rotate to an artificial segment/final orientation.
    if(!waypoint_goal_heading_enabled)
    {
        tf::Quaternion rot_quat;
        rot_quat.setRPY(0.0, 0.0, have_current_yaw ? current_yaw : 0.0);
        goal.target_pose.pose.orientation.x = rot_quat.getX();
        goal.target_pose.pose.orientation.y = rot_quat.getY();
        goal.target_pose.pose.orientation.z = rot_quat.getZ();
        goal.target_pose.pose.orientation.w = rot_quat.getW();
        return goal;
    }

    // For intermediate waypoints, keep the initial goal aligned with the current segment.
    // Only when the robot is near the waypoint do we resend the goal with a preview heading
    // toward the outgoing segment.
    if(last_point == false)
    {
        tf::Matrix3x3 rot_euler;
        tf::Quaternion rot_quat;
        const double x_curr = map_point.point.x;
        const double y_curr = map_point.point.y;
        const double x_next = map_next.point.x;
        const double y_next = map_next.point.y;
        const double delta_x_out = x_next - x_curr;
        const double delta_y_out = y_next - y_curr;
        double yaw_curr = atan2(delta_y_out, delta_x_out);

        if(have_prev_point && !use_preview_heading)
        {
            const double x_prev = map_prev.point.x;
            const double y_prev = map_prev.point.y;
            yaw_curr = atan2(y_curr - y_prev, x_curr - x_prev);
        }
        else if(have_prev_point && use_preview_heading)
        {
            const double x_prev = map_prev.point.x;
            const double y_prev = map_prev.point.y;
            const double delta_x_in = x_curr - x_prev;
            const double delta_y_in = y_curr - y_prev;
            const double incoming_norm = std::sqrt((delta_x_in * delta_x_in) + (delta_y_in * delta_y_in));
            const double outgoing_norm = std::sqrt((delta_x_out * delta_x_out) + (delta_y_out * delta_y_out));

            if(incoming_norm > 1e-6 && outgoing_norm > 1e-6)
            {
                const double preview_x = (delta_x_in / incoming_norm) + (delta_x_out / outgoing_norm);
                const double preview_y = (delta_y_in / incoming_norm) + (delta_y_out / outgoing_norm);

                if(std::sqrt((preview_x * preview_x) + (preview_y * preview_y)) > 1e-6)
                {
                    yaw_curr = atan2(preview_y, preview_x);
                }
            }
        }
        else if(!have_prev_point && !use_preview_heading && have_current_yaw)
        {
            yaw_curr = current_yaw;
        }

        if(have_current_yaw)
        {
            const double yaw_error = normalizeAngle(yaw_curr - current_yaw);
            const double clamped_yaw_error = std::max(-max_waypoint_goal_yaw_delta, std::min(max_waypoint_goal_yaw_delta, yaw_error));
            yaw_curr = current_yaw + clamped_yaw_error;
        }

        // Specify quaternions
        rot_euler.setEulerYPR(yaw_curr, 0.0, 0.0);
        rot_euler.getRotation(rot_quat);

        goal.target_pose.pose.orientation.x = rot_quat.getX();
        goal.target_pose.pose.orientation.y = rot_quat.getY();
        goal.target_pose.pose.orientation.z = rot_quat.getZ();
        goal.target_pose.pose.orientation.w = rot_quat.getW();
    }
    else
    {
        tf::Quaternion rot_quat;
        if(have_current_yaw)
        {
            rot_quat.setRPY(0.0, 0.0, current_yaw);
        }
        else
        {
            rot_quat.setRPY(0.0, 0.0, 0.0);
        }

        goal.target_pose.pose.orientation.x = rot_quat.getX();
        goal.target_pose.pose.orientation.y = rot_quat.getY();
        goal.target_pose.pose.orientation.z = rot_quat.getZ();
        goal.target_pose.pose.orientation.w = rot_quat.getW();
    }

    return goal;
}

void publishReachedWaypointMarker(
    ros::Publisher& marker_pub,
    const geometry_msgs::PointStamped& marker_point,
    int waypoint_index)
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = marker_point.header.frame_id;
    marker.header.stamp = ros::Time::now();
    marker.ns = "collected_waypoints";
    marker.id = waypoint_index;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = marker_point.point.x;
    marker.pose.position.y = marker_point.point.y;
    marker.pose.position.z = marker_point.point.z + 0.2;
    marker.scale.x = waypoint_marker_scale;
    marker.scale.y = waypoint_marker_scale;
    marker.scale.z = waypoint_marker_scale;
    marker.color.a = 1.0;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.lifetime = ros::Duration(0.0);
    marker_pub.publish(marker);
}

// The robot crossed the bisector of the incoming and outgoing segments of an
// intermediate waypoint, i.e. it went around the waypoint. A U-turn has no
// usable bisector and is never skipped this way.
bool waypointPassed(
    const geometry_msgs::PointStamped& previous,
    const geometry_msgs::PointStamped& waypoint,
    const geometry_msgs::PointStamped& next,
    const geometry_msgs::PointStamped& robot,
    double max_distance)
{
    const double in_x = waypoint.point.x - previous.point.x;
    const double in_y = waypoint.point.y - previous.point.y;
    const double out_x = next.point.x - waypoint.point.x;
    const double out_y = next.point.y - waypoint.point.y;
    const double in = std::hypot(in_x, in_y);
    const double out = std::hypot(out_x, out_y);
    if(in < 0.05 || out < 0.05)
    {
        return false;
    }
    const double dir_x = in_x / in + out_x / out;
    const double dir_y = in_y / in + out_y / out;
    if(std::hypot(dir_x, dir_y) < 0.5)
    {
        return false;
    }
    const double dx = robot.point.x - waypoint.point.x;
    const double dy = robot.point.y - waypoint.point.y;
    const double length = std::hypot(dir_x, dir_y);
    const double along = ((dx * dir_x) + (dy * dir_y)) / length;
    const double beside = std::abs((dx * dir_y) - (dy * dir_x)) / length;
    // Driving around it more than 1 m to the side: move on 1 m earlier. A goal
    // abeam would make a two-way robot switch between forward and reverse.
    return std::hypot(dx, dy) <= max_distance && along > (beside > 1.0 ? -1.0 : 0.0);
}

void publishReachedWaypointIndex(
    ros::Publisher& waypoint_index_pub,
    int waypoint_index)
{
    std_msgs::Int32 waypoint_index_msg;
    waypoint_index_msg.data = waypoint_index;
    waypoint_index_pub.publish(waypoint_index_msg);
}

bool tryGetRobotPointInFrame(
    tf::TransformListener& listener,
    const std::string& target_frame,
    geometry_msgs::PointStamped& robot_point)
{
    geometry_msgs::PointStamped base_point;
    base_point.header.frame_id = "base_link";
    base_point.header.stamp = ros::Time(0);
    base_point.point.x = 0.0;
    base_point.point.y = 0.0;
    base_point.point.z = 0.0;

    try
    {
        listener.transformPoint(target_frame, base_point, robot_point);
        return true;
    }
    catch (tf::TransformException& ex)
    {
        ROS_WARN_THROTTLE(2.0, "Unable to update waypoint proximity marker: %s", ex.what());
        return false;
    }
}

struct RobotPose2D
{
    double x;
    double y;
    double yaw;
};

bool tryGetRobotPoseInFrame(
    tf::TransformListener& listener,
    const std::string& target_frame,
    RobotPose2D& pose)
{
    tf::StampedTransform transform;

    try
    {
        listener.lookupTransform(target_frame, "base_link", ros::Time(0), transform);
        pose.x = transform.getOrigin().x();
        pose.y = transform.getOrigin().y();
        pose.yaw = tf::getYaw(transform.getRotation());
        return true;
    }
    catch (tf::TransformException& ex)
    {
        ROS_WARN_THROTTLE(2.0, "Unable to get robot pose in %s for oscillation recovery: %s", target_frame.c_str(), ex.what());
        return false;
    }
}

bool buildRtkCorrectedMapWaypoint(
    tf::TransformListener& listener,
    double goal_latitude,
    double goal_longitude,
    geometry_msgs::PointStamped& corrected_waypoint,
    double& rtk_distance)
{
    std::string invalid_reason;
    if(!latestRtkFixIsUsable(invalid_reason))
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Cannot build RTK-corrected map goal: %s.",
            invalid_reason.c_str());
        return false;
    }

    double goal_northing = 0.0;
    double goal_easting = 0.0;
    double current_northing = 0.0;
    double current_easting = 0.0;
    std::string goal_zone;
    std::string current_zone;
    RobotLocalization::NavsatConversions::LLtoUTM(
        goal_latitude,
        goal_longitude,
        goal_northing,
        goal_easting,
        goal_zone);
    RobotLocalization::NavsatConversions::LLtoUTM(
        latest_rtk_fix.latitude,
        latest_rtk_fix.longitude,
        current_northing,
        current_easting,
        current_zone);

    if(goal_zone != current_zone)
    {
        ROS_ERROR_THROTTLE(
            2.0,
            "Cannot build RTK-corrected map goal across UTM zones: goal=%s current=%s.",
            goal_zone.c_str(),
            current_zone.c_str());
        return false;
    }

    RobotPose2D robot_pose;
    if(!tryGetRobotPoseInFrame(listener, goal_frame, robot_pose))
    {
        return false;
    }

    geometry_msgs::Vector3Stamped rtk_delta_utm;
    geometry_msgs::Vector3Stamped rtk_delta_map;
    rtk_delta_utm.header.frame_id = "utm";
    rtk_delta_utm.header.stamp = ros::Time(0);
    rtk_delta_utm.vector.x = goal_easting - current_easting;
    rtk_delta_utm.vector.y = goal_northing - current_northing;
    rtk_delta_utm.vector.z = 0.0;

    try
    {
        listener.transformVector(goal_frame, rtk_delta_utm, rtk_delta_map);
    }
    catch(tf::TransformException& ex)
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Cannot rotate RTK goal correction from utm to %s: %s",
            goal_frame.c_str(),
            ex.what());
        return false;
    }

    corrected_waypoint.header.frame_id = goal_frame;
    corrected_waypoint.header.stamp = ros::Time(0);
    corrected_waypoint.point.x = robot_pose.x + rtk_delta_map.vector.x;
    corrected_waypoint.point.y = robot_pose.y + rtk_delta_map.vector.y;
    corrected_waypoint.point.z = 0.0;
    rtk_distance = std::hypot(rtk_delta_utm.vector.x, rtk_delta_utm.vector.y);
    return std::isfinite(corrected_waypoint.point.x) &&
           std::isfinite(corrected_waypoint.point.y) &&
           std::isfinite(rtk_distance);
}

void publishPreferredAvoidanceTurn(
    ros::Publisher& preferred_turn_pub,
    tf::TransformListener& listener,
    const geometry_msgs::PointStamped& current_waypoint,
    const geometry_msgs::PointStamped& next_waypoint,
    bool final_point,
    bool)
{
    RobotPose2D robot_pose;
    std_msgs::Float64 preferred_turn_msg;
    preferred_turn_msg.data = 0.0;

    if(!tryGetRobotPoseInFrame(listener, goal_frame, robot_pose))
    {
        preferred_turn_pub.publish(preferred_turn_msg);
        return;
    }

    const bool should_lookahead = !final_point;

    const geometry_msgs::PointStamped& target_waypoint =
        should_lookahead ? next_waypoint : current_waypoint;
    const double target_dx = target_waypoint.point.x - robot_pose.x;
    const double target_dy = target_waypoint.point.y - robot_pose.y;
    if(std::sqrt((target_dx * target_dx) + (target_dy * target_dy)) < 1e-3)
    {
        preferred_turn_pub.publish(preferred_turn_msg);
        return;
    }

    const double desired_yaw = std::atan2(target_dy, target_dx);
    const double yaw_error = normalizeAngle(desired_yaw - robot_pose.yaw);
    const double deadband_rad = preferred_avoidance_turn_deadband_deg * M_PI / 180.0;
    if(std::fabs(yaw_error) > deadband_rad)
    {
        preferred_turn_msg.data =
            (yaw_error > 0.0 ? 1.0 : -1.0) *
            (preferred_avoidance_turn_sign >= 0.0 ? 1.0 : -1.0);
    }

    preferred_turn_pub.publish(preferred_turn_msg);
}

void publishStop(ros::Publisher& cmd_pub)
{
    geometry_msgs::Twist stop_cmd;
    ros::Rate rate(20.0);
    for(int i = 0; i < 5 && ros::ok(); ++i)
    {
        cmd_pub.publish(stop_cmd);
        rate.sleep();
    }
}

std::string lowerCaseCopy(const std::string& input)
{
    std::string output = input;
    std::transform(
        output.begin(),
        output.end(),
        output.begin(),
        [](unsigned char character)
        {
            return static_cast<char>(std::tolower(character));
        });
    return output;
}

bool isRetryableMoveBaseFailure(
    const actionlib::SimpleClientGoalState& state,
    const std::string& state_text)
{
    // A respawned move_base cannot return ABORTED for the old action: the
    // action client reports LOST because the original server disappeared.
    // Treat that state as retryable so the current waypoint is sent again to
    // the replacement server instead of terminating the route.
    if(state == actionlib::SimpleClientGoalState::LOST)
    {
        return true;
    }
    if(state != actionlib::SimpleClientGoalState::ABORTED)
    {
        return false;
    }

    const std::string text = lowerCaseCopy(state_text);
    return text.find("valid plan") != std::string::npos ||
           text.find("valid control") != std::string::npos ||
           text.find("global plan") != std::string::npos ||
           text.find("no path") != std::string::npos ||
           text.find("oscillat") != std::string::npos;
}

bool retryLimitAllowsAnotherAttempt(int completed_retries)
{
    return navigation_failure_max_retries <= 0 ||
           completed_retries < navigation_failure_max_retries;
}

bool waitForNavigationRetry(ros::Publisher& cmd_pub)
{
    const double retry_delay = std::max(0.1, navigation_failure_retry_delay);
    const ros::Time retry_at = ros::Time::now() + ros::Duration(retry_delay);
    geometry_msgs::Twist stop_cmd;
    ros::Rate rate(20.0);

    while(ros::ok() && ros::Time::now() < retry_at)
    {
        ros::spinOnce();
        cmd_pub.publish(stop_cmd);
        rate.sleep();
    }
    return ros::ok();
}

bool waitForMoveBaseReconnect(
    MoveBaseClient& action_client,
    ros::Publisher& cmd_pub)
{
    const ros::WallTime started_at = ros::WallTime::now();
    const double poll_interval = std::max(
        0.05, move_base_reconnect_poll_interval);
    geometry_msgs::Twist stop_cmd;

    while(ros::ok())
    {
        // Never retain the last drive command while the navigation server is
        // restarting. The downstream smoother also times out independently.
        cmd_pub.publish(stop_cmd);
        if(action_client.waitForServer(ros::Duration(poll_interval)))
        {
            ROS_WARN(
                "move_base action server is available again after %.2f s. "
                "Resending the current waypoint.",
                (ros::WallTime::now() - started_at).toSec());
            return true;
        }

        const double elapsed =
            (ros::WallTime::now() - started_at).toSec();
        if(move_base_reconnect_timeout > 0.0 &&
           elapsed >= move_base_reconnect_timeout)
        {
            ROS_ERROR(
                "move_base did not return within %.1f s; keeping the robot "
                "stopped and returning to normal retry handling.",
                move_base_reconnect_timeout);
            return false;
        }
        ROS_WARN_THROTTLE(
            2.0,
            "move_base action server is unavailable; holding zero velocity "
            "while waiting for respawn.");
    }
    return false;
}

bool buildVirtualSubgoal(
    tf::TransformListener& listener,
    const geometry_msgs::PointStamped& actual_goal,
    geometry_msgs::PointStamped& virtual_goal,
    double& actual_distance)
{
    actual_distance = 0.0;
    if(!virtual_subgoal_enabled || virtual_subgoal_max_distance <= 0.0)
    {
        return false;
    }

    geometry_msgs::PointStamped robot_point;
    if(!tryGetRobotPointInFrame(listener, goal_frame, robot_point))
    {
        return false;
    }

    const double dx = actual_goal.point.x - robot_point.point.x;
    const double dy = actual_goal.point.y - robot_point.point.y;
    actual_distance = std::hypot(dx, dy);
    if(!std::isfinite(actual_distance) ||
       actual_distance <= virtual_subgoal_max_distance)
    {
        return false;
    }

    const double scale = virtual_subgoal_max_distance / actual_distance;
    virtual_goal = actual_goal;
    virtual_goal.header.frame_id = goal_frame;
    virtual_goal.header.stamp = ros::Time(0);
    virtual_goal.point.x = robot_point.point.x + (scale * dx);
    virtual_goal.point.y = robot_point.point.y + (scale * dy);
    virtual_goal.point.z = 0.0;
    return true;
}

ProactiveProxyResult findNearestFreeCostmapProxy(
    tf::TransformListener& listener,
    const geometry_msgs::PointStamped& requested_goal,
    geometry_msgs::PointStamped& proxy_goal,
    double& proxy_distance,
    int& requested_cost)
{
    proxy_distance = 0.0;
    requested_cost = -1;
    if(!proactive_waypoint_proxy_enabled ||
       !blocked_waypoint_proxy_enabled ||
       !have_latest_global_costmap ||
       latest_global_costmap.info.resolution <= 0.0 ||
       latest_global_costmap.info.width == 0 ||
       latest_global_costmap.info.height == 0 ||
       latest_global_costmap.data.empty())
    {
        return PROACTIVE_MAP_UNAVAILABLE;
    }

    if(global_costmap_timeout > 0.0 &&
       (ros::Time::now() - latest_global_costmap_received_at).toSec() >
           global_costmap_timeout)
    {
        return PROACTIVE_MAP_UNAVAILABLE;
    }

    const std::string costmap_frame = latest_global_costmap.header.frame_id;
    if(costmap_frame.empty())
    {
        return PROACTIVE_MAP_UNAVAILABLE;
    }

    geometry_msgs::PointStamped goal_in_costmap = requested_goal;
    try
    {
        if(requested_goal.header.frame_id != costmap_frame)
        {
            listener.transformPoint(
                costmap_frame, requested_goal, goal_in_costmap);
        }
    }
    catch(tf::TransformException& ex)
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Cannot transform waypoint into global costmap frame %s: %s",
            costmap_frame.c_str(),
            ex.what());
        return PROACTIVE_MAP_UNAVAILABLE;
    }

    const double resolution = latest_global_costmap.info.resolution;
    const double origin_yaw =
        tf::getYaw(latest_global_costmap.info.origin.orientation);
    const double cos_yaw = std::cos(origin_yaw);
    const double sin_yaw = std::sin(origin_yaw);
    const double origin_x = latest_global_costmap.info.origin.position.x;
    const double origin_y = latest_global_costmap.info.origin.position.y;

    const auto worldToCell = [&](double wx, double wy, int& mx, int& my)
    {
        const double dx = wx - origin_x;
        const double dy = wy - origin_y;
        const double local_x = (cos_yaw * dx) + (sin_yaw * dy);
        const double local_y = (-sin_yaw * dx) + (cos_yaw * dy);
        mx = static_cast<int>(std::floor(local_x / resolution));
        my = static_cast<int>(std::floor(local_y / resolution));
        return mx >= 0 && my >= 0 &&
            mx < static_cast<int>(latest_global_costmap.info.width) &&
            my < static_cast<int>(latest_global_costmap.info.height);
    };

    const auto cellToWorld = [&](int mx, int my, double& wx, double& wy)
    {
        const double local_x = (static_cast<double>(mx) + 0.5) * resolution;
        const double local_y = (static_cast<double>(my) + 0.5) * resolution;
        wx = origin_x + (cos_yaw * local_x) - (sin_yaw * local_y);
        wy = origin_y + (sin_yaw * local_x) + (cos_yaw * local_y);
    };

    const auto cellCost = [&](int mx, int my)
    {
        const std::size_t index =
            static_cast<std::size_t>(my) * latest_global_costmap.info.width +
            static_cast<std::size_t>(mx);
        return static_cast<int>(latest_global_costmap.data[index]);
    };

    int goal_mx = 0;
    int goal_my = 0;
    if(!worldToCell(
           goal_in_costmap.point.x,
           goal_in_costmap.point.y,
           goal_mx,
           goal_my))
    {
        return PROACTIVE_MAP_UNAVAILABLE;
    }

    requested_cost = cellCost(goal_mx, goal_my);
    if(requested_cost >= 0 && requested_cost <= proactive_proxy_max_cost)
    {
        return PROACTIVE_ORIGINAL_FREE;
    }

    geometry_msgs::PointStamped robot_in_costmap;
    const bool have_robot = tryGetRobotPointInFrame(
        listener, costmap_frame, robot_in_costmap);
    const int cell_radius = static_cast<int>(std::ceil(
        blocked_waypoint_proxy_max_radius / resolution));
    bool found = false;
    double best_distance = std::numeric_limits<double>::infinity();
    double best_robot_distance = std::numeric_limits<double>::infinity();
    int best_cost = std::numeric_limits<int>::max();
    double best_x = 0.0;
    double best_y = 0.0;

    for(int dy = -cell_radius; dy <= cell_radius; ++dy)
    {
        for(int dx = -cell_radius; dx <= cell_radius; ++dx)
        {
            const int mx = goal_mx + dx;
            const int my = goal_my + dy;
            if(mx < 0 || my < 0 ||
               mx >= static_cast<int>(latest_global_costmap.info.width) ||
               my >= static_cast<int>(latest_global_costmap.info.height))
            {
                continue;
            }

            double candidate_x = 0.0;
            double candidate_y = 0.0;
            cellToWorld(mx, my, candidate_x, candidate_y);
            const double distance = std::hypot(
                candidate_x - goal_in_costmap.point.x,
                candidate_y - goal_in_costmap.point.y);
            if(distance > blocked_waypoint_proxy_max_radius + 1e-9)
            {
                continue;
            }

            const int cost = cellCost(mx, my);
            if(cost < 0 || cost > proactive_proxy_max_cost)
            {
                continue;
            }

            const double robot_distance = have_robot ? std::hypot(
                candidate_x - robot_in_costmap.point.x,
                candidate_y - robot_in_costmap.point.y) : 0.0;
            if(!found ||
               distance < best_distance - 1e-6 ||
               (std::fabs(distance - best_distance) <= 1e-6 &&
                (cost < best_cost ||
                 (cost == best_cost && robot_distance < best_robot_distance))))
            {
                found = true;
                best_distance = distance;
                best_robot_distance = robot_distance;
                best_cost = cost;
                best_x = candidate_x;
                best_y = candidate_y;
            }
        }
    }

    if(!found)
    {
        return PROACTIVE_BLOCKED_NO_PROXY;
    }

    geometry_msgs::PointStamped proxy_in_costmap = goal_in_costmap;
    proxy_in_costmap.header.frame_id = costmap_frame;
    proxy_in_costmap.header.stamp = ros::Time(0);
    proxy_in_costmap.point.x = best_x;
    proxy_in_costmap.point.y = best_y;
    proxy_in_costmap.point.z = 0.0;
    try
    {
        if(costmap_frame == goal_frame)
        {
            proxy_goal = proxy_in_costmap;
        }
        else
        {
            listener.transformPoint(goal_frame, proxy_in_costmap, proxy_goal);
        }
    }
    catch(tf::TransformException& ex)
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Cannot transform waypoint proxy from %s into %s: %s",
            costmap_frame.c_str(),
            goal_frame.c_str(),
            ex.what());
        return PROACTIVE_MAP_UNAVAILABLE;
    }

    proxy_goal.header.frame_id = goal_frame;
    proxy_goal.header.stamp = ros::Time(0);
    proxy_distance = best_distance;
    return PROACTIVE_PROXY_FOUND;
}

bool makePlanToPoint(
    ros::ServiceClient& make_plan_client,
    const geometry_msgs::PointStamped& candidate)
{
    nav_msgs::GetPlan make_plan;
    // An empty start frame asks move_base to use its current robot pose.
    make_plan.request.start.header.frame_id.clear();
    make_plan.request.goal.header.frame_id = goal_frame;
    make_plan.request.goal.header.stamp = ros::Time::now();
    make_plan.request.goal.pose.position.x = candidate.point.x;
    make_plan.request.goal.pose.position.y = candidate.point.y;
    make_plan.request.goal.pose.position.z = 0.0;
    make_plan.request.goal.pose.orientation.w = 1.0;
    make_plan.request.tolerance = 0.0;

    if(!make_plan_client.call(make_plan))
    {
        ROS_WARN_THROTTLE(
            2.0,
            "Could not call %s while looking for a reachable waypoint proxy.",
            make_plan_service.c_str());
        return false;
    }
    return !make_plan.response.plan.poses.empty();
}

bool findReachableProxyGoal(
    ros::ServiceClient& make_plan_client,
    tf::TransformListener& listener,
    const geometry_msgs::PointStamped& blocked_goal,
    int search_round,
    geometry_msgs::PointStamped& proxy_goal)
{
    if(!blocked_waypoint_proxy_enabled)
    {
        return false;
    }

    if(!make_plan_client.exists() &&
       !make_plan_client.waitForExistence(
           ros::Duration(std::max(0.0, make_plan_service_wait_timeout))))
    {
        ROS_WARN(
            "Cannot search for a waypoint proxy because %s is unavailable.",
            make_plan_service.c_str());
        return false;
    }

    geometry_msgs::PointStamped robot_point;
    if(!tryGetRobotPointInFrame(listener, goal_frame, robot_point))
    {
        return false;
    }

    const int angular_samples = std::max(4, blocked_waypoint_proxy_angular_samples);
    const int max_candidates = std::max(
        1,
        blocked_waypoint_proxy_max_candidates_per_retry);
    const double angular_step = (2.0 * M_PI) / static_cast<double>(angular_samples);
    const double base_angle = std::atan2(
        robot_point.point.y - blocked_goal.point.y,
        robot_point.point.x - blocked_goal.point.x);
    const double min_radius = std::max(0.05, blocked_waypoint_proxy_min_radius);
    const double max_radius = std::max(min_radius, blocked_waypoint_proxy_max_radius);
    const double radius_step = std::max(0.05, blocked_waypoint_proxy_radius_step);

    std::vector<double> search_radii;
    for(double radius = min_radius;
        radius <= max_radius + 1e-6;
        radius += radius_step)
    {
        search_radii.push_back(std::min(radius, max_radius));
    }
    if(search_radii.empty() || search_radii.back() < max_radius - 1e-6)
    {
        search_radii.push_back(max_radius);
    }

    const int directions_per_retry = std::max(
        1,
        (max_candidates + static_cast<int>(search_radii.size()) - 1) /
            static_cast<int>(search_radii.size()));
    const int round_offset =
        (((search_round * directions_per_retry) % angular_samples) +
            angular_samples) % angular_samples;
    int candidates_checked = 0;
    for(int order = 0; order < angular_samples; ++order)
    {
        int ordered_offset = 0;
        if(order > 0)
        {
            const int magnitude = (order + 1) / 2;
            ordered_offset = (order % 2 == 1) ? magnitude : -magnitude;
        }

        for(const double radius : search_radii)
        {
            if(candidates_checked >= max_candidates)
            {
                break;
            }
            candidates_checked++;
            const double angle = base_angle +
                static_cast<double>(round_offset + ordered_offset) * angular_step;
            geometry_msgs::PointStamped candidate = blocked_goal;
            candidate.header.frame_id = goal_frame;
            candidate.header.stamp = ros::Time(0);
            candidate.point.x = blocked_goal.point.x + (radius * std::cos(angle));
            candidate.point.y = blocked_goal.point.y + (radius * std::sin(angle));
            candidate.point.z = 0.0;

            if(makePlanToPoint(make_plan_client, candidate))
            {
                proxy_goal = candidate;
                ROS_WARN(
                    "Using reachable proxy x=%.3f y=%.3f, %.2f m from blocked goal x=%.3f y=%.3f.",
                    proxy_goal.point.x,
                    proxy_goal.point.y,
                    radius,
                    blocked_goal.point.x,
                    blocked_goal.point.y);
                return true;
            }
        }
        if(candidates_checked >= max_candidates)
        {
            break;
        }
    }

    ROS_WARN(
        "No reachable proxy was found in %d candidate(s), %.2f..%.2f m around blocked goal x=%.3f y=%.3f. The same navigation stage will be retried.",
        candidates_checked,
        min_radius,
        max_radius,
        blocked_goal.point.x,
        blocked_goal.point.y);
    return false;
}

bool waitForRobotYawInFrame(
    tf::TransformListener& listener,
    const std::string& target_frame,
    double timeout,
    double& yaw)
{
    ros::Rate rate(20.0);
    const ros::Time start_time = ros::Time::now();

    while(ros::ok() && ((ros::Time::now() - start_time).toSec() < timeout))
    {
        ros::spinOnce();
        if(tryGetRobotYawInFrame(listener, target_frame, yaw))
        {
            return true;
        }
        rate.sleep();
    }

    return tryGetRobotYawInFrame(listener, target_frame, yaw);
}

bool alignYawToTargetPID(
    tf::TransformListener& listener,
    ros::Publisher& cmd_pub,
    const std::string& target_frame,
    double target_yaw)
{
    const double tolerance_rad = return_heading_pid_tolerance_deg * M_PI / 180.0;
    const double max_angular_speed = std::max(0.01, std::fabs(return_heading_pid_max_angular_speed));
    const double min_angular_speed =
        std::min(max_angular_speed, std::max(0.0, std::fabs(return_heading_pid_min_angular_speed)));
    const double integral_limit = std::max(0.0, return_heading_pid_integral_limit);
    const double settle_time = std::max(0.0, return_heading_pid_settle_time);
    const double timeout = std::max(1.0, return_heading_pid_timeout);

    double previous_error = 0.0;
    double error_integral = 0.0;
    bool have_previous_error = false;
    ros::Time previous_time = ros::Time::now();
    ros::Time settled_since(0);
    const ros::Time start_time = ros::Time::now();

    ROS_INFO(
        "Return heading PID started. Target yaw: %.1f deg, tolerance: %.1f deg.",
        target_yaw * 180.0 / M_PI,
        return_heading_pid_tolerance_deg);

    ros::Rate rate(30.0);
    while(ros::ok() && ((ros::Time::now() - start_time).toSec() < timeout))
    {
        ros::spinOnce();

        RobotPose2D current_pose;
        if(!tryGetRobotPoseInFrame(listener, target_frame, current_pose))
        {
            publishStop(cmd_pub);
            rate.sleep();
            continue;
        }

        const ros::Time now = ros::Time::now();
        const double dt = std::max(1e-3, (now - previous_time).toSec());
        const double error = normalizeAngle(target_yaw - current_pose.yaw);
        const double abs_error = std::fabs(error);

        if(abs_error <= tolerance_rad)
        {
            publishStop(cmd_pub);
            if(settled_since.toSec() <= 0.0)
            {
                settled_since = now;
            }

            if((now - settled_since).toSec() >= settle_time)
            {
                ROS_INFO(
                    "Return heading PID finished. Final yaw error: %.2f deg.",
                    error * 180.0 / M_PI);
                return true;
            }

            previous_time = now;
            previous_error = error;
            have_previous_error = true;
            rate.sleep();
            continue;
        }

        settled_since = ros::Time(0);

        error_integral += error * dt;
        if(integral_limit > 0.0)
        {
            error_integral = std::max(-integral_limit, std::min(integral_limit, error_integral));
        }

        const double error_derivative = have_previous_error ? (normalizeAngle(error - previous_error) / dt) : 0.0;
        double angular_cmd =
            (return_heading_pid_kp * error) +
            (return_heading_pid_ki * error_integral) +
            (return_heading_pid_kd * error_derivative);

        angular_cmd = std::max(-max_angular_speed, std::min(max_angular_speed, angular_cmd));
        if(std::fabs(angular_cmd) < min_angular_speed)
        {
            angular_cmd = (error >= 0.0 ? 1.0 : -1.0) * min_angular_speed;
        }

        geometry_msgs::Twist cmd;
        cmd.angular.z = angular_cmd;
        cmd_pub.publish(cmd);

        previous_time = now;
        previous_error = error;
        have_previous_error = true;
        rate.sleep();
    }

    publishStop(cmd_pub);

    RobotPose2D final_pose;
    if(tryGetRobotPoseInFrame(listener, target_frame, final_pose))
    {
        ROS_WARN(
            "Return heading PID timed out after %.1fs. Final yaw error: %.2f deg.",
            timeout,
            normalizeAngle(target_yaw - final_pose.yaw) * 180.0 / M_PI);
    }
    else
    {
        ROS_WARN("Return heading PID timed out after %.1fs and final yaw could not be read.", timeout);
    }

    return false;
}

void alignTowardWaypointIfNeeded(
    tf::TransformListener& listener,
    ros::Publisher& cmd_pub,
    const geometry_msgs::PointStamped& waypoint,
    int waypoint_index,
    int total_waypoints)
{
    RobotPose2D robot_pose;
    if(!tryGetRobotPoseInFrame(listener, goal_frame, robot_pose))
    {
        return;
    }

    const double dx = waypoint.point.x - robot_pose.x;
    const double dy = waypoint.point.y - robot_pose.y;
    const double distance = std::sqrt((dx * dx) + (dy * dy));
    const double desired_yaw = std::atan2(dy, dx);
    const double yaw_error = normalizeAngle(desired_yaw - robot_pose.yaw);

    ROS_INFO(
        "Waypoint %d/%d robot-to-goal: dist=%.2fm bearing=%.1fdeg yaw=%.1fdeg err=%.1fdeg.",
        waypoint_index,
        total_waypoints,
        distance,
        desired_yaw * 180.0 / M_PI,
        robot_pose.yaw * 180.0 / M_PI,
        yaw_error * 180.0 / M_PI);

    if(!waypoint_pre_align_enabled ||
       distance <= waypoint_pre_align_min_goal_distance ||
       std::fabs(yaw_error) <= waypoint_pre_align_angle_threshold)
    {
        return;
    }

    if(!coarseTurnClearanceAvailable())
    {
        ROS_WARN(
            "Coarse turn toward waypoint %d/%d was not started; move_base will handle this turn.",
            waypoint_index,
            total_waypoints);
        return;
    }

    const double exit_angle = std::min(
        std::fabs(waypoint_pre_align_angle_threshold),
        std::max(0.02, std::fabs(waypoint_pre_align_exit_angle_threshold)));
    const double max_angular_speed = std::max(
        0.01,
        std::fabs(waypoint_pre_align_max_angular_speed));
    const double min_angular_speed = std::min(
        max_angular_speed,
        std::max(0.0, std::fabs(waypoint_pre_align_min_angular_speed)));
    const double angular_kp = std::max(0.0, waypoint_pre_align_angular_kp);
    const double timeout = std::max(1.0, waypoint_pre_align_timeout);

    // Select the turn direction once. Near +/-pi both directions are equally
    // short and tiny pose/plan changes otherwise make the planner alternate
    // signs. Keeping this sign is the key part of the coarse-turn state.
    double turn_direction = yaw_error >= 0.0 ? 1.0 : -1.0;
    if(std::fabs(std::fabs(yaw_error) - M_PI) < (5.0 * M_PI / 180.0))
    {
        double scan_turn_direction = turn_direction;
        if(chooseRecoveryTurnDirection(scan_turn_direction))
        {
            turn_direction = scan_turn_direction;
        }
    }

    ROS_WARN(
        "Coarse turn toward waypoint %d/%d started: error=%.1fdeg, fixed direction=%s, exit<=%.1fdeg, angular speed %.2f..%.2frad/s.",
        waypoint_index,
        total_waypoints,
        yaw_error * 180.0 / M_PI,
        turn_direction > 0.0 ? "left" : "right",
        exit_angle * 180.0 / M_PI,
        min_angular_speed,
        max_angular_speed);

    const ros::Time start_time = ros::Time::now();
    ros::Rate rate(20.0);
    while(ros::ok() && (ros::Time::now() - start_time).toSec() < timeout)
    {
        ros::spinOnce();

        if(!coarseTurnClearanceAvailable())
        {
            publishStop(cmd_pub);
            ROS_WARN(
                "Coarse turn toward waypoint %d/%d stopped for LiDAR safety; move_base will continue.",
                waypoint_index,
                total_waypoints);
            return;
        }

        RobotPose2D current_pose;
        if(!tryGetRobotPoseInFrame(listener, goal_frame, current_pose))
        {
            geometry_msgs::Twist stop_cmd;
            cmd_pub.publish(stop_cmd);
            rate.sleep();
            continue;
        }

        const double current_error = normalizeAngle(desired_yaw - current_pose.yaw);
        const double abs_error = std::fabs(current_error);
        if(abs_error <= exit_angle)
        {
            publishStop(cmd_pub);
            ROS_INFO(
                "Coarse turn toward waypoint %d/%d finished with %.1fdeg remaining; handing control to move_base.",
                waypoint_index,
                total_waypoints,
                abs_error * 180.0 / M_PI);
            return;
        }

        const double angular_speed = clampDouble(
            angular_kp * abs_error,
            min_angular_speed,
            max_angular_speed);
        geometry_msgs::Twist cmd;
        cmd.angular.z = turn_direction * angular_speed;
        cmd_pub.publish(cmd);

        ROS_INFO_THROTTLE(
            1.0,
            "Coarse turn waypoint %d/%d: remaining=%.1fdeg direction=%s cmd_w=%.2frad/s.",
            waypoint_index,
            total_waypoints,
            abs_error * 180.0 / M_PI,
            turn_direction > 0.0 ? "left" : "right",
            cmd.angular.z);
        rate.sleep();
    }

    publishStop(cmd_pub);
    ROS_WARN(
        "Coarse turn toward waypoint %d/%d timed out after %.1fs; move_base will continue.",
        waypoint_index,
        total_waypoints,
        timeout);
}

bool driveDirectToWaypoint(
    tf::TransformListener& listener,
    ros::Publisher& cmd_pub,
    ros::Publisher& marker_pub,
    const geometry_msgs::PointStamped& waypoint,
    int waypoint_index,
    int total_waypoints)
{
    const bool final_waypoint = waypoint_index >= total_waypoints;
    const double configured_tolerance =
        (final_waypoint && direct_waypoint_final_goal_tolerance > 0.0) ?
            direct_waypoint_final_goal_tolerance :
            direct_waypoint_goal_tolerance;
    const double fallback_tolerance =
        (waypoint_advance_radius > 0.0) ? waypoint_advance_radius : 1.0;
    const double goal_tolerance = std::max(
        0.05,
        configured_tolerance > 0.0 ? configured_tolerance : fallback_tolerance);
    const double cruise_speed = std::max(0.0, direct_waypoint_cruise_speed);
    const double min_speed = std::min(cruise_speed, std::max(0.0, direct_waypoint_min_speed));
    const double slow_radius = std::max(goal_tolerance + 0.05, direct_waypoint_slow_radius);
    const double max_angular_speed = std::max(0.01, std::fabs(direct_waypoint_max_angular_speed));
    const double min_turn_speed =
        std::min(max_angular_speed, std::max(0.0, std::fabs(direct_waypoint_min_turn_speed)));
    const double in_place_angle_threshold =
        std::max(0.2, std::min(M_PI, std::fabs(direct_waypoint_in_place_angle_threshold)));
    const double control_frequency = std::max(1.0, direct_waypoint_control_frequency);
    const double near_goal_heading_radius =
        std::max(goal_tolerance, std::fabs(direct_waypoint_near_goal_heading_radius));
    const double near_goal_max_speed =
        std::min(cruise_speed, std::max(0.0, std::fabs(direct_waypoint_near_goal_max_speed)));
    const double near_goal_max_angular_speed =
        std::min(max_angular_speed, std::max(0.0, std::fabs(direct_waypoint_near_goal_max_angular_speed)));

    bool marker_turned_green = false;
    double best_distance = 1e9;
    double closest_distance = 1e9;
    bool have_stable_desired_yaw = false;
    double stable_desired_yaw = 0.0;
    bool near_goal_overshoot_recovery = false;
    ros::Time last_progress_time = ros::Time::now();
    ros::Rate rate(control_frequency);

    ROS_INFO(
        "Direct waypoint drive started for waypoint %d/%d. Goal tolerance: %.2fm.",
        waypoint_index,
        total_waypoints,
        goal_tolerance);

    while(ros::ok())
    {
        ros::spinOnce();

        RobotPose2D robot_pose;
        if(!tryGetRobotPoseInFrame(listener, goal_frame, robot_pose))
        {
            publishStop(cmd_pub);
            rate.sleep();
            continue;
        }

        const double dx = waypoint.point.x - robot_pose.x;
        const double dy = waypoint.point.y - robot_pose.y;
        const double distance = std::sqrt((dx * dx) + (dy * dy));

        closest_distance = std::min(closest_distance, distance);
        if(!near_goal_overshoot_recovery &&
           closest_distance <= near_goal_heading_radius &&
           distance > (closest_distance + direct_waypoint_progress_epsilon))
        {
            near_goal_overshoot_recovery = true;
            have_stable_desired_yaw = false;
            ROS_WARN(
                "Waypoint %d/%d distance increased from %.3fm to %.3fm near goal; "
                "releasing heading hold and steering back to the waypoint.",
                waypoint_index,
                total_waypoints,
                closest_distance,
                distance);
        }

        if(!marker_turned_green && distance <= waypoint_marker_activation_radius)
        {
            publishReachedWaypointMarker(marker_pub, waypoint, waypoint_index);
            marker_turned_green = true;
            ROS_INFO(
                "Waypoint %d/%d entered marker activation radius (%.3f m <= %.3f m).",
                waypoint_index,
                total_waypoints,
                distance,
                waypoint_marker_activation_radius);
        }

        if(distance <= goal_tolerance)
        {
            if(!marker_turned_green)
            {
                publishReachedWaypointMarker(marker_pub, waypoint, waypoint_index);
            }
            publishStop(cmd_pub);
            ROS_INFO(
                "Direct waypoint drive reached waypoint %d/%d (%.3f m <= %.3f m).",
                waypoint_index,
                total_waypoints,
                distance,
                goal_tolerance);
            return true;
        }

        const ros::Time now = ros::Time::now();
        if((best_distance - distance) >= direct_waypoint_progress_epsilon)
        {
            best_distance = distance;
            last_progress_time = now;
        }

        if(direct_waypoint_progress_timeout > 0.0 &&
           (now - last_progress_time).toSec() > direct_waypoint_progress_timeout)
        {
            publishStop(cmd_pub);
            ROS_WARN(
                "Direct waypoint drive timed out for waypoint %d/%d. Best distance %.2fm, current distance %.2fm.",
                waypoint_index,
                total_waypoints,
                best_distance,
                distance);
            return false;
        }

        const bool near_goal_heading_hold =
            !near_goal_overshoot_recovery &&
            near_goal_heading_radius > goal_tolerance &&
            distance <= near_goal_heading_radius;
        if(!near_goal_heading_hold || !have_stable_desired_yaw)
        {
            stable_desired_yaw = std::atan2(dy, dx);
            have_stable_desired_yaw = true;
        }

        const double desired_yaw =
            near_goal_heading_hold ? stable_desired_yaw : std::atan2(dy, dx);
        const double yaw_error = normalizeAngle(desired_yaw - robot_pose.yaw);
        const double abs_yaw_error = std::fabs(yaw_error);

        geometry_msgs::Twist cmd;
        double angular_cmd = clampDouble(
            direct_waypoint_angular_kp * yaw_error,
            -max_angular_speed,
            max_angular_speed);

        if(abs_yaw_error > in_place_angle_threshold && !near_goal_heading_hold)
        {
            cmd.linear.x = 0.0;
            if(std::fabs(angular_cmd) < min_turn_speed)
            {
                angular_cmd = (yaw_error >= 0.0 ? 1.0 : -1.0) * min_turn_speed;
            }
        }
        else
        {
            double speed = cruise_speed;
            if(distance < slow_radius)
            {
                const double slow_scale = clampDouble(
                    (distance - goal_tolerance) / std::max(0.01, slow_radius - goal_tolerance),
                    0.0,
                    1.0);
                speed = min_speed + ((cruise_speed - min_speed) * slow_scale);
            }

            const double heading_scale = clampDouble(
                1.0 - (0.65 * abs_yaw_error / in_place_angle_threshold),
                0.25,
                1.0);
            cmd.linear.x = speed * heading_scale;
            if(near_goal_heading_hold && near_goal_max_speed > 0.0)
            {
                cmd.linear.x = std::min(cmd.linear.x, near_goal_max_speed);
            }
        }

        if(near_goal_heading_hold)
        {
            angular_cmd = clampDouble(
                angular_cmd,
                -near_goal_max_angular_speed,
                near_goal_max_angular_speed);
        }

        cmd.angular.z = angular_cmd;
        cmd_pub.publish(cmd);

        ROS_INFO_THROTTLE(
            1.0,
            "Direct waypoint %d/%d: dist=%.2fm bearing=%.1fdeg yaw=%.1fdeg err=%.1fdeg cmd=(%.2f, %.2f).",
            waypoint_index,
            total_waypoints,
            distance,
            desired_yaw * 180.0 / M_PI,
            robot_pose.yaw * 180.0 / M_PI,
            yaw_error * 180.0 / M_PI,
            cmd.linear.x,
            cmd.angular.z);

        rate.sleep();
    }

    publishStop(cmd_pub);
    return false;
}

bool driveDistanceInFrame(
    tf::TransformListener& listener,
    ros::Publisher& cmd_pub,
    const std::string& target_frame,
    double distance,
    double speed)
{
    if(std::fabs(distance) < 1e-6)
    {
        return true;
    }

    RobotPose2D start_pose;
    if(!tryGetRobotPoseInFrame(listener, target_frame, start_pose))
    {
        return false;
    }

    geometry_msgs::Twist cmd;
    cmd.linear.x = (distance > 0.0 ? 1.0 : -1.0) * std::fabs(speed);
    const double target_distance = std::fabs(distance);
    const double timeout = std::max(4.0, (target_distance / std::max(0.05, std::fabs(speed))) * 3.0);

    ros::Rate rate(20.0);
    const ros::Time start_time = ros::Time::now();
    while(ros::ok() && ((ros::Time::now() - start_time).toSec() < timeout))
    {
        RobotPose2D current_pose;
        if(tryGetRobotPoseInFrame(listener, target_frame, current_pose))
        {
            const double dx = current_pose.x - start_pose.x;
            const double dy = current_pose.y - start_pose.y;
            if(std::sqrt((dx * dx) + (dy * dy)) >= target_distance)
            {
                publishStop(cmd_pub);
                return true;
            }
        }

        cmd_pub.publish(cmd);
        rate.sleep();
    }

    publishStop(cmd_pub);
    return false;
}

bool rotateAngleInFrame(
    tf::TransformListener& listener,
    ros::Publisher& cmd_pub,
    const std::string& target_frame,
    double angle_rad,
    double angular_speed)
{
    if(std::fabs(angle_rad) < 1e-6)
    {
        return true;
    }

    RobotPose2D start_pose;
    if(!tryGetRobotPoseInFrame(listener, target_frame, start_pose))
    {
        return false;
    }

    geometry_msgs::Twist cmd;
    cmd.angular.z = (angle_rad > 0.0 ? 1.0 : -1.0) * std::fabs(angular_speed);
    const double target_angle = std::fabs(angle_rad);
    const double timeout = std::max(3.0, (target_angle / std::max(0.05, std::fabs(angular_speed))) * 3.0);

    ros::Rate rate(20.0);
    const ros::Time start_time = ros::Time::now();
    while(ros::ok() && ((ros::Time::now() - start_time).toSec() < timeout))
    {
        RobotPose2D current_pose;
        if(tryGetRobotPoseInFrame(listener, target_frame, current_pose))
        {
            if(std::fabs(normalizeAngle(current_pose.yaw - start_pose.yaw)) >= target_angle)
            {
                publishStop(cmd_pub);
                return true;
            }
        }

        cmd_pub.publish(cmd);
        rate.sleep();
    }

    publishStop(cmd_pub);
    return false;
}

bool performOscillationRecovery(
    tf::TransformListener& listener,
    ros::Publisher& cmd_pub,
    int recovery_attempt_count)
{
    double turn_direction = 1.0;
    const bool have_scan_direction = chooseRecoveryTurnDirection(turn_direction);
    if((recovery_attempt_count % 2) == 0)
    {
        turn_direction *= -1.0;
    }

    const double turn_angle_rad = turn_direction * oscillation_recovery_turn_angle_deg * M_PI / 180.0;
    const char* turn_side = (turn_direction > 0.0) ? "left" : "right";

    ROS_WARN(
        "Executing oscillation recovery maneuver: sidestep %s by rotating %.1fdeg, driving %.2fm, then rotating back. Scan guidance: %s.",
        turn_side,
        oscillation_recovery_turn_angle_deg,
        oscillation_recovery_forward_distance,
        (have_scan_direction ? "yes" : "no"));

    publishStop(cmd_pub);
    ros::Duration(0.2).sleep();

    const bool rotated = rotateAngleInFrame(
        listener,
        cmd_pub,
        "odom",
        turn_angle_rad,
        oscillation_recovery_angular_speed);

    ros::Duration(0.2).sleep();

    const bool advanced = driveDistanceInFrame(
        listener,
        cmd_pub,
        "odom",
        oscillation_recovery_forward_distance,
        oscillation_recovery_linear_speed);

    ros::Duration(0.2).sleep();

    const bool rotated_back = rotateAngleInFrame(
        listener,
        cmd_pub,
        "odom",
        -turn_angle_rad,
        oscillation_recovery_angular_speed);

    publishStop(cmd_pub);
    ros::Duration(0.5).sleep();

    return rotated && advanced && rotated_back;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "gps_waypoint"); //initiate node called gps_waypoint
    ros::NodeHandle n;
    int currentWaypointIndex = 0;
    int startWaypointIndex = 1;
    int totalWaypoints = 0;
    int reachedWaypoints = 0;
    std::string waypointFollowingStatusTopic;
    ROS_INFO("Initiated gps_waypoint node");
    MoveBaseClient ac("/move_base", true);
    tf::TransformListener tf_listener;
    //construct an action client that we use to communication with the action named move_base.
    //Setting true is telling the constructor to start ros::spin()

    // Initiate publisher to send end of node message
    ros::param::param<std::string>(
        "/outdoor_waypoint_nav/waypoint_following_status_topic",
        waypointFollowingStatusTopic,
        "/outdoor_waypoint_nav/waypoint_following_status");
    ros::Publisher pubWaypointNodeEnded =
        n.advertise<std_msgs::Bool>(waypointFollowingStatusTopic, 100);
    ros::Publisher pubWaypointReachedIndex = n.advertise<std_msgs::Int32>(
        "/outdoor_waypoint_nav/waypoint_reached_index",
        1,
        true);
    ros::Publisher pubWaypointMarkers = n.advertise<visualization_msgs::Marker>(
        "/outdoor_waypoint_nav/collected_waypoints",
        100,
        true);
    ros::param::param<std::string>("/outdoor_waypoint_nav/waypoint_cmd_topic", waypoint_cmd_topic, "/cmd_vel");
    ros::param::param<std::string>(
        "/outdoor_waypoint_nav/waypoint_pre_align_cmd_topic",
        waypoint_pre_align_cmd_topic,
        waypoint_cmd_topic);
    ros::Publisher pubRecoveryCmd = n.advertise<geometry_msgs::Twist>(waypoint_cmd_topic, 10);
    ros::Publisher pubPreAlignCmd =
        n.advertise<geometry_msgs::Twist>(waypoint_pre_align_cmd_topic, 10);

    //wait for the action server to come up
    while(!ac.waitForServer(ros::Duration(5.0)))
    {
        wait_count++;
        if(wait_count > 3)
        {
            ROS_ERROR("move_base action server did not come up, killing gps_waypoint node...");
            // False is a failure report. True is reserved for a completed route.
            std_msgs::Bool node_ended;
            node_ended.data = false;
            pubWaypointNodeEnded.publish(node_ended);
            ros::shutdown();
            return 0;
        }
        ROS_INFO("Waiting for the move_base action server to come up");
    }

    //Get Longitude and Latitude goals from text file

    //Count number of waypoints
    ros::param::get("/outdoor_waypoint_nav/coordinates_file", path_local);
    ros::param::param<std::string>("/outdoor_waypoint_nav/goal_frame", goal_frame, "map");
    ros::param::param<std::string>("/outdoor_waypoint_nav/waypoint_marker_frame", waypoint_marker_frame, goal_frame);
    ros::param::param<std::string>("/outdoor_waypoint_nav/waypoint_marker_topic", waypoint_marker_topic, "/outdoor_waypoint_nav/collected_waypoints");
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_marker_scale", waypoint_marker_scale, 0.7);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_marker_activation_radius", waypoint_marker_activation_radius, 0.675);
    ros::param::param<double>("/outdoor_waypoint_nav/max_waypoint_goal_yaw_delta", max_waypoint_goal_yaw_delta, 0.60);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_heading_preview_radius", waypoint_heading_preview_radius, 1.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/waypoint_goal_heading_enabled", waypoint_goal_heading_enabled, true);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_advance_radius", waypoint_advance_radius, 0.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/oscillation_recovery_enabled", oscillation_recovery_enabled, true);
    ros::param::param<int>("/outdoor_waypoint_nav/oscillation_recovery_max_attempts", oscillation_recovery_max_attempts, 2);
    ros::param::param<double>("/outdoor_waypoint_nav/oscillation_recovery_reverse_distance", oscillation_recovery_reverse_distance, 1.0);
    ros::param::param<double>("/outdoor_waypoint_nav/oscillation_recovery_turn_angle_deg", oscillation_recovery_turn_angle_deg, 90.0);
    ros::param::param<double>("/outdoor_waypoint_nav/oscillation_recovery_forward_distance", oscillation_recovery_forward_distance, 1.5);
    ros::param::param<double>("/outdoor_waypoint_nav/oscillation_recovery_linear_speed", oscillation_recovery_linear_speed, 0.30);
    ros::param::param<double>("/outdoor_waypoint_nav/oscillation_recovery_angular_speed", oscillation_recovery_angular_speed, 0.45);
    ros::param::param<bool>("/outdoor_waypoint_nav/safety_replan_enabled", safety_replan_enabled, true);
    ros::param::param<std::string>("/outdoor_waypoint_nav/safety_replan_topic", safety_replan_topic, "/outdoor_waypoint_nav/replan_requested");
    ros::param::param<double>("/outdoor_waypoint_nav/safety_replan_cooldown", safety_replan_cooldown, 0.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/auto_replan_current_goal_enabled", auto_replan_current_goal_enabled, false);
    ros::param::param<double>("/outdoor_waypoint_nav/auto_replan_current_goal_interval", auto_replan_current_goal_interval, 1.5);
    ros::param::param<std::string>("/outdoor_waypoint_nav/preferred_avoidance_turn_topic", preferred_avoidance_turn_topic, "/outdoor_waypoint_nav/preferred_avoidance_turn_direction");
    ros::param::param<double>("/outdoor_waypoint_nav/preferred_avoidance_turn_deadband_deg", preferred_avoidance_turn_deadband_deg, 8.0);
    ros::param::param<double>("/outdoor_waypoint_nav/preferred_avoidance_turn_sign", preferred_avoidance_turn_sign, 1.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/waypoint_pre_align_enabled", waypoint_pre_align_enabled, false);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_angle_threshold", waypoint_pre_align_angle_threshold, 0.35);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_min_goal_distance", waypoint_pre_align_min_goal_distance, 0.80);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_exit_angle_threshold", waypoint_pre_align_exit_angle_threshold, 0.52);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_angular_kp", waypoint_pre_align_angular_kp, 0.45);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_min_angular_speed", waypoint_pre_align_min_angular_speed, 0.20);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_max_angular_speed", waypoint_pre_align_max_angular_speed, 0.30);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_timeout", waypoint_pre_align_timeout, 20.0);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_min_scan_clearance", waypoint_pre_align_min_scan_clearance, 0.0);
    ros::param::param<double>("/outdoor_waypoint_nav/waypoint_pre_align_scan_timeout", waypoint_pre_align_scan_timeout, 0.5);
    ros::param::param<bool>("/outdoor_waypoint_nav/return_to_start_enabled", return_to_start_enabled, true);
    ros::param::param<bool>("/outdoor_waypoint_nav/reverse_waypoint_order", reverse_waypoint_order, false);
    ros::param::param<int>("/outdoor_waypoint_nav/start_waypoint_index", startWaypointIndex, 1);
    ros::param::param<bool>("/outdoor_waypoint_nav/return_heading_pid_enabled", return_heading_pid_enabled, true);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_kp", return_heading_pid_kp, 1.4);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_ki", return_heading_pid_ki, 0.02);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_kd", return_heading_pid_kd, 0.08);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_tolerance_deg", return_heading_pid_tolerance_deg, 5.0);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_max_angular_speed", return_heading_pid_max_angular_speed, 0.8);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_min_angular_speed", return_heading_pid_min_angular_speed, 0.12);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_integral_limit", return_heading_pid_integral_limit, 1.0);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_settle_time", return_heading_pid_settle_time, 0.4);
    ros::param::param<double>("/outdoor_waypoint_nav/return_heading_pid_timeout", return_heading_pid_timeout, 12.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/direct_waypoint_drive_enabled", direct_waypoint_drive_enabled, false);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_goal_tolerance", direct_waypoint_goal_tolerance, 0.10);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_final_goal_tolerance", direct_waypoint_final_goal_tolerance, 0.10);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_cruise_speed", direct_waypoint_cruise_speed, 0.45);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_min_speed", direct_waypoint_min_speed, 0.12);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_slow_radius", direct_waypoint_slow_radius, 2.0);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_angular_kp", direct_waypoint_angular_kp, 1.25);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_max_angular_speed", direct_waypoint_max_angular_speed, 0.60);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_min_turn_speed", direct_waypoint_min_turn_speed, 0.16);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_in_place_angle_threshold", direct_waypoint_in_place_angle_threshold, 1.55);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_progress_timeout", direct_waypoint_progress_timeout, 20.0);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_progress_epsilon", direct_waypoint_progress_epsilon, 0.05);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_control_frequency", direct_waypoint_control_frequency, 20.0);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_near_goal_heading_radius", direct_waypoint_near_goal_heading_radius, 0.0);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_near_goal_max_speed", direct_waypoint_near_goal_max_speed, 0.08);
    ros::param::param<double>("/outdoor_waypoint_nav/direct_waypoint_near_goal_max_angular_speed", direct_waypoint_near_goal_max_angular_speed, 0.15);
    ros::param::param<bool>("/outdoor_waypoint_nav/rtk_arrival_enabled", rtk_arrival_enabled, false);
    ros::param::param<bool>("/outdoor_waypoint_nav/degraded_gnss_arrival_enabled", degraded_gnss_arrival_enabled, false);
    ros::param::param<std::string>("/outdoor_waypoint_nav/rtk_fix_topic", rtk_fix_topic, "/outdoor_waypoint_nav/gps/fix_selected");
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_arrival_radius", rtk_arrival_radius, 0.10);
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_final_arrival_radius", rtk_final_arrival_radius, 0.10);
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_arrival_hold_time", rtk_arrival_hold_time, 1.0);
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_fix_timeout", rtk_fix_timeout, 1.0);
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_max_horizontal_stddev", rtk_max_horizontal_stddev, 0.20);
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_initial_fix_wait_timeout", rtk_initial_fix_wait_timeout, 10.0);
    ros::param::param<double>("/outdoor_waypoint_nav/rtk_goal_retry_delay", rtk_goal_retry_delay, 1.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/navigation_failure_retry_enabled", navigation_failure_retry_enabled, false);
    ros::param::param<double>("/outdoor_waypoint_nav/navigation_failure_retry_delay", navigation_failure_retry_delay, 1.0);
    ros::param::param<int>("/outdoor_waypoint_nav/navigation_failure_max_retries", navigation_failure_max_retries, 0);
    ros::param::param<double>("/outdoor_waypoint_nav/move_base_reconnect_timeout", move_base_reconnect_timeout, 30.0);
    ros::param::param<double>("/outdoor_waypoint_nav/move_base_reconnect_poll_interval", move_base_reconnect_poll_interval, 0.25);
    ros::param::param<bool>("/outdoor_waypoint_nav/virtual_subgoal_enabled", virtual_subgoal_enabled, false);
    ros::param::param<double>("/outdoor_waypoint_nav/virtual_subgoal_max_distance", virtual_subgoal_max_distance, 100.0);
    ros::param::param<double>("/outdoor_waypoint_nav/virtual_subgoal_costmap_margin", virtual_subgoal_costmap_margin, 15.0);
    ros::param::param<bool>("/outdoor_waypoint_nav/blocked_waypoint_proxy_enabled", blocked_waypoint_proxy_enabled, false);
    ros::param::param<bool>("/outdoor_waypoint_nav/proactive_waypoint_proxy_enabled", proactive_waypoint_proxy_enabled, false);
    ros::param::param<int>("/outdoor_waypoint_nav/blocked_waypoint_proxy_after_retries", blocked_waypoint_proxy_after_retries, 1);
    ros::param::param<double>("/outdoor_waypoint_nav/blocked_waypoint_proxy_min_radius", blocked_waypoint_proxy_min_radius, 1.15);
    ros::param::param<double>("/outdoor_waypoint_nav/blocked_waypoint_proxy_max_radius", blocked_waypoint_proxy_max_radius, 1.40);
    ros::param::param<double>("/outdoor_waypoint_nav/blocked_waypoint_proxy_radius_step", blocked_waypoint_proxy_radius_step, 0.25);
    ros::param::param<int>("/outdoor_waypoint_nav/blocked_waypoint_proxy_angular_samples", blocked_waypoint_proxy_angular_samples, 12);
    ros::param::param<int>("/outdoor_waypoint_nav/blocked_waypoint_proxy_max_candidates_per_retry", blocked_waypoint_proxy_max_candidates_per_retry, 6);
    ros::param::param<std::string>("/outdoor_waypoint_nav/make_plan_service", make_plan_service, "/move_base/make_plan");
    ros::param::param<double>("/outdoor_waypoint_nav/make_plan_service_wait_timeout", make_plan_service_wait_timeout, 1.0);
    ros::param::param<std::string>("/outdoor_waypoint_nav/global_costmap_topic", global_costmap_topic, "/move_base/global_costmap/costmap");
    ros::param::param<double>("/outdoor_waypoint_nav/global_costmap_timeout", global_costmap_timeout, 1.5);
    ros::param::param<int>("/outdoor_waypoint_nav/proactive_proxy_max_cost", proactive_proxy_max_cost, 10);
    rtk_arrival_radius = std::max(0.0, rtk_arrival_radius);
    rtk_final_arrival_radius = std::max(0.0, rtk_final_arrival_radius);
    rtk_arrival_hold_time = std::max(0.0, rtk_arrival_hold_time);
    rtk_fix_timeout = std::max(0.0, rtk_fix_timeout);
    rtk_max_horizontal_stddev = std::max(0.0, rtk_max_horizontal_stddev);
    rtk_initial_fix_wait_timeout = std::max(0.0, rtk_initial_fix_wait_timeout);
    rtk_goal_retry_delay = std::max(0.1, rtk_goal_retry_delay);
    navigation_failure_retry_delay = std::max(0.1, navigation_failure_retry_delay);
    navigation_failure_max_retries = std::max(0, navigation_failure_max_retries);
    move_base_reconnect_timeout = std::max(0.0, move_base_reconnect_timeout);
    move_base_reconnect_poll_interval = std::max(0.05, move_base_reconnect_poll_interval);
    virtual_subgoal_max_distance = std::max(1.0, virtual_subgoal_max_distance);
    virtual_subgoal_costmap_margin = std::max(0.0, virtual_subgoal_costmap_margin);
    blocked_waypoint_proxy_after_retries = std::max(1, blocked_waypoint_proxy_after_retries);
    blocked_waypoint_proxy_min_radius = std::max(0.05, blocked_waypoint_proxy_min_radius);
    blocked_waypoint_proxy_max_radius = std::max(
        blocked_waypoint_proxy_min_radius,
        blocked_waypoint_proxy_max_radius);
    blocked_waypoint_proxy_radius_step = std::max(0.05, blocked_waypoint_proxy_radius_step);
    blocked_waypoint_proxy_angular_samples = std::max(4, blocked_waypoint_proxy_angular_samples);
    blocked_waypoint_proxy_max_candidates_per_retry = std::max(1, blocked_waypoint_proxy_max_candidates_per_retry);
    ros::param::param<bool>("/outdoor_waypoint_nav/smooth_waypoint_transition", smooth_waypoint_transition, false);
    ros::param::param<double>("/outdoor_waypoint_nav/skip_passed_waypoint_distance", skip_passed_waypoint_distance, 0.0);
    ros::param::param<double>("/outdoor_waypoint_nav/skip_blocked_waypoint_timeout", skip_blocked_waypoint_timeout, 0.0);
    ros::param::param<double>("/outdoor_waypoint_nav/skip_blocked_waypoint_distance", skip_blocked_waypoint_distance, 3.5);
    ros::param::param<std::string>("/outdoor_waypoint_nav/skip_blocked_status_topic", skip_blocked_status_topic, "");
    ros::param::param<std::string>("/outdoor_waypoint_nav/corner_aim_topic", corner_aim_topic, "");
    ros::param::param<double>("/outdoor_waypoint_nav/corner_preview_distance", corner_preview_distance, 0.0);
    // The robot's roscore outlives the launch files. Consume these so a later
    // launch of another flow does not inherit them; send_goals_3D sets them again.
    for(const char* name : {"smooth_waypoint_transition", "skip_passed_waypoint_distance",
                            "skip_blocked_waypoint_timeout", "skip_blocked_waypoint_distance",
                            "skip_blocked_status_topic", "corner_aim_topic", "corner_preview_distance"})
    {
        ros::param::del(std::string("/outdoor_waypoint_nav/") + name);
    }
    make_plan_service_wait_timeout = std::max(0.0, make_plan_service_wait_timeout);
    global_costmap_timeout = std::max(0.0, global_costmap_timeout);
    proactive_proxy_max_cost = std::max(0, std::min(100, proactive_proxy_max_cost));

    if(virtual_subgoal_enabled)
    {
        double global_costmap_width = 0.0;
        double global_costmap_height = 0.0;
        if(ros::param::get("/move_base/global_costmap/width", global_costmap_width) &&
           ros::param::get("/move_base/global_costmap/height", global_costmap_height))
        {
            const double safe_costmap_radius =
                (0.5 * std::min(global_costmap_width, global_costmap_height)) -
                virtual_subgoal_costmap_margin;
            if(safe_costmap_radius <= 1.0)
            {
                ROS_ERROR(
                    "Virtual subgoals disabled: global costmap %.1fx%.1f m with %.1f m margin leaves no usable planning radius.",
                    global_costmap_width,
                    global_costmap_height,
                    virtual_subgoal_costmap_margin);
                virtual_subgoal_enabled = false;
            }
            else if(virtual_subgoal_max_distance > safe_costmap_radius)
            {
                ROS_WARN(
                    "Clamping virtual_subgoal_max_distance from %.1f m to %.1f m for the %.1fx%.1f m rolling global costmap.",
                    virtual_subgoal_max_distance,
                    safe_costmap_radius,
                    global_costmap_width,
                    global_costmap_height);
                virtual_subgoal_max_distance = safe_costmap_radius;
            }
        }
        else
        {
            ROS_WARN(
                "Could not read global costmap width/height; using configured virtual subgoal distance %.1f m.",
                virtual_subgoal_max_distance);
        }
    }

    if(blocked_waypoint_proxy_enabled && rtk_arrival_enabled &&
       blocked_waypoint_proxy_max_radius >= rtk_arrival_radius)
    {
        const double allowed_proxy_radius = rtk_arrival_radius - 0.05;
        if(allowed_proxy_radius < blocked_waypoint_proxy_min_radius)
        {
            ROS_ERROR(
                "Waypoint proxy disabled: RTK intermediate arrival radius %.2f m is smaller than proxy minimum radius %.2f m plus margin.",
                rtk_arrival_radius,
                blocked_waypoint_proxy_min_radius);
            blocked_waypoint_proxy_enabled = false;
        }
        else
        {
            ROS_WARN(
                "Clamping waypoint proxy maximum radius from %.2f m to %.2f m so it remains inside the %.2f m RTK arrival radius.",
                blocked_waypoint_proxy_max_radius,
                allowed_proxy_radius,
                rtk_arrival_radius);
            blocked_waypoint_proxy_max_radius = allowed_proxy_radius;
        }
    }
    if(waypoint_marker_topic != "/outdoor_waypoint_nav/collected_waypoints")
    {
        pubWaypointMarkers.shutdown();
        pubWaypointMarkers = n.advertise<visualization_msgs::Marker>(waypoint_marker_topic, 100, true);
    }
    ros::Publisher pubPreferredAvoidanceTurn =
        n.advertise<std_msgs::Float64>(preferred_avoidance_turn_topic, 10);
    ros::ServiceClient makePlanClient =
        n.serviceClient<nav_msgs::GetPlan>(make_plan_service);
    ros::Subscriber subGlobalCostmap =
        n.subscribe(global_costmap_topic, 1, globalCostmapCB);
    ros::Subscriber subScan = n.subscribe("/front/scan", 20, scanCB);
    ros::Subscriber subSafetyReplan = n.subscribe(safety_replan_topic, 10, safetyReplanCB);
    ros::Subscriber subMotionStatus;
    if(!skip_blocked_status_topic.empty())
    {
        subMotionStatus = n.subscribe(skip_blocked_status_topic, 5, motionStatusCB);
    }
    ROS_INFO(
        "Obstacle navigation resilience: retry=%s delay=%.1fs max_retries=%d "
        "(0=unlimited), move_base_reconnect=%.1fs (0=unlimited), "
        "virtual_subgoal=%s max_distance=%.1fm, waypoint_proxy=%s "
        "proactive=%s radius=%.2f..%.2fm after_retry=%d "
        "candidates_per_retry=%d.",
        navigation_failure_retry_enabled ? "enabled" : "disabled",
        navigation_failure_retry_delay,
        navigation_failure_max_retries,
        move_base_reconnect_timeout,
        virtual_subgoal_enabled ? "enabled" : "disabled",
        virtual_subgoal_max_distance,
        blocked_waypoint_proxy_enabled ? "enabled" : "disabled",
        proactive_waypoint_proxy_enabled ? "enabled" : "disabled",
        blocked_waypoint_proxy_min_radius,
        blocked_waypoint_proxy_max_radius,
        blocked_waypoint_proxy_after_retries,
        blocked_waypoint_proxy_max_candidates_per_retry);
    if(waypoint_pre_align_enabled)
    {
        ROS_INFO(
            "Coarse waypoint turn enabled: cmd_topic=%s trigger>%.1fdeg exit<=%.1fdeg speed=%.2f..%.2frad/s timeout=%.1fs scan_clearance=%.2fm.",
            waypoint_pre_align_cmd_topic.c_str(),
            std::fabs(waypoint_pre_align_angle_threshold) * 180.0 / M_PI,
            std::fabs(waypoint_pre_align_exit_angle_threshold) * 180.0 / M_PI,
            std::fabs(waypoint_pre_align_min_angular_speed),
            std::fabs(waypoint_pre_align_max_angular_speed),
            waypoint_pre_align_timeout,
            waypoint_pre_align_min_scan_clearance);
    }
    ros::Subscriber subRtkFix;
    if(rtk_arrival_enabled)
    {
        subRtkFix = n.subscribe(rtk_fix_topic, 20, rtkFixCB);
        ROS_INFO(
            "GNSS waypoint arrival enabled: topic=%s intermediate_radius=%.3fm final_radius=%.3fm hold=%.2fs timeout=%.2fs precise_rtk_max_stddev=%.3fm degraded_gnss=%s.",
            rtk_fix_topic.c_str(),
            rtk_arrival_radius,
            rtk_final_arrival_radius,
            rtk_arrival_hold_time,
            rtk_fix_timeout,
            rtk_max_horizontal_stddev,
            degraded_gnss_arrival_enabled ? "enabled" : "disabled");

        const ros::Time wait_started = ros::Time::now();
        ros::Rate fix_wait_rate(20.0);
        std::string invalid_reason;
        bool precise_rtk = false;
        while(ros::ok() && !latestArrivalFixIsUsable(invalid_reason, precise_rtk))
        {
            ros::spinOnce();
            if(rtk_initial_fix_wait_timeout > 0.0 &&
               (ros::Time::now() - wait_started).toSec() >= rtk_initial_fix_wait_timeout)
            {
                ROS_ERROR(
                    "No usable GNSS fix on %s after %.1fs: %s. Waypoint following will not start.",
                    rtk_fix_topic.c_str(),
                    rtk_initial_fix_wait_timeout,
                    invalid_reason.c_str());
                std_msgs::Bool node_ended;
                node_ended.data = false;
                pubWaypointNodeEnded.publish(node_ended);
                ros::shutdown();
                return 0;
            }
            ROS_WARN_THROTTLE(
                2.0,
                "Waiting for usable GNSS fix on %s: %s.",
                rtk_fix_topic.c_str(),
                invalid_reason.c_str());
            fix_wait_rate.sleep();
        }
    }
    numWaypoints = countWaypointsInFile(path_local);
    totalWaypoints = static_cast<int>(numWaypoints);
    ROS_INFO("Starting waypoint following for %d waypoint(s).", totalWaypoints);

    //Reading waypoints from text file and output results
    waypointVect = getWaypoints(path_local);
    if(totalWaypoints <= 0 || waypointVect.empty())
    {
        ROS_ERROR("No valid waypoint is available. Waypoint following will not start.");
        std_msgs::Bool node_ended;
        node_ended.data = false;
        pubWaypointNodeEnded.publish(node_ended);
        ros::shutdown();
        return 0;
    }
    if(reverse_waypoint_order)
    {
        std::reverse(waypointVect.begin(), waypointVect.end());
        ROS_INFO(
            "Reverse waypoint order enabled: following waypoint %d back through waypoint 1.",
            totalWaypoints);
    }

    const int requestedStartWaypointIndex = startWaypointIndex;
    startWaypointIndex = std::max(1, std::min(startWaypointIndex, totalWaypoints));
    if(startWaypointIndex != requestedStartWaypointIndex)
    {
        ROS_WARN(
            "Requested start waypoint WP%d is outside 1..%d; clamped to WP%d.",
            requestedStartWaypointIndex,
            totalWaypoints,
            startWaypointIndex);
    }
    currentWaypointIndex = startWaypointIndex - 1;
    reachedWaypoints = startWaypointIndex - 1;
    publishReachedWaypointIndex(
        pubWaypointReachedIndex,
        startWaypointIndex - 1);
    if(startWaypointIndex > 1)
    {
        ROS_WARN(
            "Resuming route at waypoint %d/%d; waypoints 1..%d are treated as already completed.",
            startWaypointIndex,
            totalWaypoints,
            startWaypointIndex - 1);
    }

    double initial_robot_yaw = 0.0;
    bool have_initial_robot_yaw = waitForRobotYawInFrame(tf_listener, goal_frame, 5.0, initial_robot_yaw);
    if(have_initial_robot_yaw)
    {
        ROS_INFO("Captured initial robot yaw: %.1f deg.", initial_robot_yaw * 180.0 / M_PI);
    }
    else
    {
        ROS_WARN("Could not capture initial robot yaw before driving. Will retry before first goal.");
    }

    std::unique_ptr<ros::Publisher> corner_aim_publisher;
    outdoor_waypoint_nav::RouteAim corner_aim;
    ros::Time corner_aim_time(0);
    if(!corner_aim_topic.empty() && corner_preview_distance > 0.0)
    {
        corner_aim_publisher.reset(
            new ros::Publisher(n.advertise<geometry_msgs::PointStamped>(corner_aim_topic, 1)));
        corner_aim.preview = corner_preview_distance;
    }

    // Iterate through vector of waypoints for setting goals
    for(iter = waypointVect.begin() + (startWaypointIndex - 1);
        iter < waypointVect.end();
        iter++)
    {
        currentWaypointIndex++;

        //Setting goal:
        latiGoal = iter->first;
        longiGoal = iter->second;
        bool final_point = false;

        //set next goal point if not at last waypoint
        if(iter < (waypointVect.end() - 1))
        {
            iter++;
            latiNext = iter->first;
            longiNext = iter->second;
            iter--;
        }
        else //set to current
        {
            latiNext = iter->first;
            longiNext = iter->second;
            final_point = true;
        }

        ROS_INFO("Waypoint %d/%d selected", currentWaypointIndex, totalWaypoints);
        ROS_INFO("Waypoint %d/%d latitude: %.8f", currentWaypointIndex, totalWaypoints, latiGoal);
        ROS_INFO("Waypoint %d/%d longitude: %.8f", currentWaypointIndex, totalWaypoints, longiGoal);
        resetRtkArrivalWindow();

        // Resolve the saved latitude/longitude through the same UTM -> map
        // transform used by the collector marker. Never reuse an odom anchor:
        // map -> odom may be corrected between collection and navigation.
        const std::size_t current_waypoint_offset =
            static_cast<std::size_t>(currentWaypointIndex - 1);
        const std::size_t next_waypoint_offset = final_point ?
            current_waypoint_offset : current_waypoint_offset + 1;
        if(!resolveWaypointGoalPoint(
               tf_listener,
               current_waypoint_offset,
               latiGoal,
               longiGoal,
               map_point) ||
           !resolveWaypointGoalPoint(
               tf_listener,
               next_waypoint_offset,
               latiNext,
               longiNext,
               map_next))
        {
            ROS_ERROR(
                "Waypoint %d/%d cannot be transformed from latitude/longitude into %s. Navigation will not start.",
                currentWaypointIndex,
                totalWaypoints,
                goal_frame.c_str());
            std_msgs::Bool node_ended;
            node_ended.data = false;
            pubWaypointNodeEnded.publish(node_ended);
            ros::shutdown();
            return 0;
        }

        ROS_INFO(
            "Waypoint %d/%d transformed in %s frame: x=%.3f y=%.3f",
            currentWaypointIndex,
            totalWaypoints,
            goal_frame.c_str(),
            map_point.point.x,
            map_point.point.y);

        alignTowardWaypointIfNeeded(
            tf_listener,
            pubPreAlignCmd,
            map_point,
            currentWaypointIndex,
            totalWaypoints);

        if(direct_waypoint_drive_enabled)
        {
            ac.cancelAllGoals();
            const bool reached_directly = driveDirectToWaypoint(
                tf_listener,
                pubRecoveryCmd,
                pubWaypointMarkers,
                map_point,
                currentWaypointIndex,
                totalWaypoints);

            if(reached_directly)
            {
                reachedWaypoints++;
                publishReachedWaypointIndex(pubWaypointReachedIndex, currentWaypointIndex);
                continue;
            }

            ROS_ERROR("Direct waypoint drive failed for waypoint %d/%d.", currentWaypointIndex, totalWaypoints);
            ROS_INFO("Exiting node...");
            std_msgs::Bool node_ended;
            // False means the controller stopped without completing the route.
            // Evaluators only finalize a run when this status is true.
            node_ended.data = false;
            pubWaypointNodeEnded.publish(node_ended);
            ros::shutdown();
            return 0;
        }

        bool have_prev_point = false;
        geometry_msgs::PointStamped map_prev;
        if(currentWaypointIndex > 1)
        {
            const double latiPrev = waypointVect[currentWaypointIndex - 2].first;
            const double longiPrev = waypointVect[currentWaypointIndex - 2].second;
            if(!resolveWaypointGoalPoint(
                   tf_listener,
                   static_cast<std::size_t>(currentWaypointIndex - 2),
                   latiPrev,
                   longiPrev,
                   map_prev))
            {
                ROS_ERROR(
                    "Previous waypoint %d/%d cannot be transformed from latitude/longitude into %s.",
                    currentWaypointIndex - 1,
                    totalWaypoints,
                    goal_frame.c_str());
                std_msgs::Bool node_ended;
                node_ended.data = false;
                pubWaypointNodeEnded.publish(node_ended);
                ros::shutdown();
                return 0;
            }
            have_prev_point = true;
        }

        // Previous, current and following way points. Only a few metres beyond the
        // current one matter, way points are collected at least 1 m apart.
        std::vector<outdoor_waypoint_nav::RoutePoint> aim_route;
        if(corner_aim_publisher)
        {
            geometry_msgs::PointStamped before = map_prev;
            if(have_prev_point || tryGetRobotPointInFrame(tf_listener, goal_frame, before))
            {
                aim_route.push_back({before.point.x, before.point.y});
                aim_route.push_back({map_point.point.x, map_point.point.y});
                for(std::size_t k = next_waypoint_offset;
                    !final_point && k < waypointVect.size() && k < next_waypoint_offset + 10;
                    ++k)
                {
                    geometry_msgs::PointStamped later;
                    if(!resolveWaypointGoalPoint(
                           tf_listener, k, waypointVect[k].first, waypointVect[k].second, later))
                    {
                        break;
                    }
                    aim_route.push_back({later.point.x, later.point.y});
                }
            }
        }

        bool waypoint_reached = false;
        bool marker_turned_green = false;
        // State of the obstacle-covered-waypoint rules for this waypoint.
        geometry_msgs::PointStamped segment_start = map_prev;
        bool have_segment_start = have_prev_point;
        double closest_distance = std::numeric_limits<double>::infinity();
        ros::Time last_progress_time = ros::Time::now();
        int recovery_attempt_count = 0;
        int navigation_failure_retry_count = 0;
        int proxy_search_round = 0;
        geometry_msgs::PointStamped active_map_point = map_point;
        bool have_navigation_override = false;
        bool navigation_override_is_virtual = false;
        geometry_msgs::PointStamped navigation_override_point;
        geometry_msgs::PointStamped navigation_override_anchor_point;
        while(ros::ok() && !waypoint_reached)
        {
            bool waypoint_reached_by_radius = false;
            bool waypoint_reached_by_rtk = false;
            double current_robot_yaw = 0.0;
            const bool have_current_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, current_robot_yaw);
            if(!have_initial_robot_yaw && have_current_yaw)
            {
                initial_robot_yaw = current_robot_yaw;
                have_initial_robot_yaw = true;
                ROS_INFO("Captured initial robot yaw before first goal: %.1f deg.", initial_robot_yaw * 180.0 / M_PI);
            }

            geometry_msgs::PointStamped navigation_map_point = active_map_point;
            bool navigation_goal_is_virtual = false;
            bool navigation_goal_is_proxy = false;
            geometry_msgs::PointStamped navigation_proxy_anchor_point = active_map_point;
            double actual_goal_distance = 0.0;
            if(have_navigation_override)
            {
                navigation_map_point = navigation_override_point;
                navigation_proxy_anchor_point = navigation_override_anchor_point;
                navigation_goal_is_virtual = navigation_override_is_virtual;
                navigation_goal_is_proxy = true;
            }
            else if(buildVirtualSubgoal(
                        tf_listener,
                        active_map_point,
                        navigation_map_point,
                        actual_goal_distance))
            {
                navigation_goal_is_virtual = true;
                navigation_proxy_anchor_point = navigation_map_point;
                ROS_INFO(
                    "Waypoint %d/%d is %.1f m away; sending virtual subgoal %.1f m ahead at x=%.3f y=%.3f.",
                    currentWaypointIndex,
                    totalWaypoints,
                    actual_goal_distance,
                    virtual_subgoal_max_distance,
                    navigation_map_point.point.x,
                    navigation_map_point.point.y);
            }

            const bool proactive_proxy_allowed_for_stage =
                proactive_waypoint_proxy_enabled &&
                blocked_waypoint_proxy_enabled &&
                !navigation_goal_is_proxy &&
                (navigation_goal_is_virtual || !final_point);
            if(proactive_proxy_allowed_for_stage)
            {
                geometry_msgs::PointStamped proactive_proxy;
                double proactive_proxy_distance = 0.0;
                int requested_goal_cost = -1;
                const ProactiveProxyResult proactive_result =
                    findNearestFreeCostmapProxy(
                        tf_listener,
                        navigation_map_point,
                        proactive_proxy,
                        proactive_proxy_distance,
                        requested_goal_cost);

                if(proactive_result == PROACTIVE_PROXY_FOUND)
                {
                    navigation_proxy_anchor_point = navigation_map_point;
                    navigation_map_point = proactive_proxy;
                    navigation_goal_is_proxy = true;
                    ROS_WARN(
                        "Waypoint %d/%d goal is occupied in the global costmap "
                        "(cost=%d). Using nearest free proxy %.2f m away at "
                        "x=%.3f y=%.3f; the route will continue to the next "
                        "waypoint after arrival.",
                        currentWaypointIndex,
                        totalWaypoints,
                        requested_goal_cost,
                        proactive_proxy_distance,
                        navigation_map_point.point.x,
                        navigation_map_point.point.y);
                }
                else if(proactive_result == PROACTIVE_MAP_UNAVAILABLE)
                {
                    ROS_WARN_THROTTLE(
                        2.0,
                        "Waiting for a fresh global costmap before validating "
                        "waypoint %d/%d.",
                        currentWaypointIndex,
                        totalWaypoints);
                    publishStop(pubRecoveryCmd);
                    if(waitForNavigationRetry(pubRecoveryCmd))
                    {
                        continue;
                    }
                    break;
                }
                else if(proactive_result == PROACTIVE_BLOCKED_NO_PROXY)
                {
                    ROS_WARN_THROTTLE(
                        2.0,
                        "Waypoint %d/%d is occupied (cost=%d), but no free "
                        "proxy exists within %.2f m. Holding safely and "
                        "checking the updated costmap again.",
                        currentWaypointIndex,
                        totalWaypoints,
                        requested_goal_cost,
                        blocked_waypoint_proxy_max_radius);
                    publishStop(pubRecoveryCmd);
                    if(waitForNavigationRetry(pubRecoveryCmd))
                    {
                        continue;
                    }
                    break;
                }
            }

            move_base_msgs::MoveBaseGoal goal = buildGoal(
                have_prev_point,
                map_prev,
                navigation_map_point,
                !final_point,
                map_next,
                final_point,
                false,
                have_current_yaw,
                current_robot_yaw);

            ROS_INFO(
                "Sending %s%s for waypoint %d/%d at x=%.3f y=%.3f",
                navigation_goal_is_virtual ? "virtual subgoal" : "goal",
                navigation_goal_is_proxy ? " proxy" : "",
                currentWaypointIndex,
                totalWaypoints,
                navigation_map_point.point.x,
                navigation_map_point.point.y);
            ac.sendGoal(goal);
            last_auto_replan_time = ros::Time::now();

            bool preview_goal_sent = final_point ||
                navigation_goal_is_virtual ||
                navigation_goal_is_proxy ||
                !waypoint_goal_heading_enabled;
            while(ros::ok())
            {
                ros::spinOnce();

                if(rtkArrivalConfirmed(
                       latiGoal,
                       longiGoal,
                       currentWaypointIndex,
                       totalWaypoints))
                {
                    waypoint_reached_by_rtk = true;
                    if(!smooth_waypoint_transition || final_point)
                    {
                        ac.cancelGoal();
                        publishStop(pubRecoveryCmd);
                    }
                    break;
                }

                publishPreferredAvoidanceTurn(
                    pubPreferredAvoidanceTurn,
                    tf_listener,
                    navigation_map_point,
                    (navigation_goal_is_virtual || navigation_goal_is_proxy) ?
                        navigation_map_point : map_next,
                    (navigation_goal_is_virtual || navigation_goal_is_proxy) ?
                        true : final_point,
                    preview_goal_sent);

                geometry_msgs::PointStamped aim_robot;
                if(!aim_route.empty() && !navigation_goal_is_virtual && !navigation_goal_is_proxy &&
                   tryGetRobotPointInFrame(tf_listener, goal_frame, aim_robot))
                {
                    const ros::Time now = ros::Time::now();
                    const double dt = (now - corner_aim_time).toSec();
                    if(dt < 0.0 || dt > 1.0)
                    {
                        corner_aim.reset();
                    }
                    corner_aim_time = now;
                    const outdoor_waypoint_nav::RoutePoint aim = corner_aim.update(
                        aim_route, {aim_robot.point.x, aim_robot.point.y}, dt);
                    geometry_msgs::PointStamped message;
                    message.header.frame_id = goal_frame;
                    message.header.stamp = now;
                    message.point.x = aim.x;
                    message.point.y = aim.y;
                    corner_aim_publisher->publish(message);
                }

                geometry_msgs::PointStamped robot_point;
                if(tryGetRobotPointInFrame(tf_listener, waypoint_marker_frame, robot_point))
                {
                    const double dx = robot_point.point.x - active_map_point.point.x;
                    const double dy = robot_point.point.y - active_map_point.point.y;
                    const double distance_to_waypoint = std::sqrt((dx * dx) + (dy * dy));

                    if(!final_point)
                    {
                        if(!have_segment_start)
                        {
                            segment_start = robot_point;
                            have_segment_start = true;
                        }
                        const ros::Time now = ros::Time::now();
                        if(distance_to_waypoint < closest_distance - 0.25 ||
                           distance_to_waypoint > skip_blocked_waypoint_distance ||
                           !motion_allowed)
                        {
                            closest_distance = std::min(closest_distance, distance_to_waypoint);
                            last_progress_time = now;
                        }
                        const bool passed = skip_passed_waypoint_distance > 0.0 &&
                            waypointPassed(segment_start, active_map_point, map_next,
                                           robot_point, skip_passed_waypoint_distance);
                        const bool blocked = skip_blocked_waypoint_timeout > 0.0 &&
                            (now - last_progress_time).toSec() > skip_blocked_waypoint_timeout;
                        if(passed || blocked)
                        {
                            ROS_WARN(
                                "Waypoint %d/%d %s at %.2f m from it. Continuing with the next waypoint.",
                                currentWaypointIndex,
                                totalWaypoints,
                                passed ? "was driven around" : "could not be approached any further",
                                distance_to_waypoint);
                            waypoint_reached_by_radius = true;
                            break;
                        }
                    }

                    if(!preview_goal_sent && distance_to_waypoint <= waypoint_heading_preview_radius)
                    {
                        double preview_robot_yaw = 0.0;
                        const bool have_preview_robot_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, preview_robot_yaw);
                        move_base_msgs::MoveBaseGoal preview_goal = buildGoal(
                            have_prev_point,
                            map_prev,
                            navigation_map_point,
                            !final_point,
                            map_next,
                            final_point,
                            true,
                            have_preview_robot_yaw,
                            preview_robot_yaw);
                        ac.sendGoal(preview_goal);
                        last_auto_replan_time = ros::Time::now();
                        preview_goal_sent = true;
                        ROS_INFO(
                            "Waypoint %d/%d entered heading preview radius (%.3f m <= %.3f m).",
                            currentWaypointIndex,
                            totalWaypoints,
                            distance_to_waypoint,
                            waypoint_heading_preview_radius);
                    }

                    if(!marker_turned_green && distance_to_waypoint <= waypoint_marker_activation_radius)
                    {
                        publishReachedWaypointMarker(pubWaypointMarkers, map_point, currentWaypointIndex);
                        marker_turned_green = true;
                        ROS_INFO(
                            "Waypoint %d/%d entered marker activation radius (%.3f m <= %.3f m).",
                            currentWaypointIndex,
                            totalWaypoints,
                            distance_to_waypoint,
                            waypoint_marker_activation_radius);
                    }

                    const bool advance_to_next_waypoint = !final_point;
                    const bool finish_final_waypoint =
                        final_point && (totalWaypoints == 1 || !return_to_start_enabled);
                    const bool handoff_final_waypoint_to_return =
                        final_point && totalWaypoints > 1 && return_to_start_enabled;
                    if(!rtk_arrival_enabled &&
                       waypoint_advance_radius > 0.0 &&
                       distance_to_waypoint <= waypoint_advance_radius &&
                       (advance_to_next_waypoint || finish_final_waypoint || handoff_final_waypoint_to_return))
                    {
                        waypoint_reached_by_radius = true;
                        if(finish_final_waypoint)
                        {
                            ROS_INFO(
                                "Final waypoint %d/%d entered advance radius (%.3f m <= %.3f m). "
                                "Finishing without waiting for move_base SUCCEEDED.",
                                currentWaypointIndex,
                                totalWaypoints,
                                distance_to_waypoint,
                                waypoint_advance_radius);
                            ac.cancelAllGoals();
                            publishStop(pubRecoveryCmd);
                        }
                        else if(handoff_final_waypoint_to_return)
                        {
                            ROS_INFO(
                                "Last waypoint %d/%d entered advance radius (%.3f m <= %.3f m). "
                                "Handing off to return-to-start goal without waiting for SUCCEEDED.",
                                currentWaypointIndex,
                                totalWaypoints,
                                distance_to_waypoint,
                                waypoint_advance_radius);
                        }
                        else
                        {
                            ROS_INFO(
                                "Waypoint %d/%d entered advance radius (%.3f m <= %.3f m). "
                                "Sending the next waypoint without waiting for SUCCEEDED.",
                                currentWaypointIndex,
                                totalWaypoints,
                                distance_to_waypoint,
                                waypoint_advance_radius);
                        }
                    }
                }

                if(waypoint_reached_by_radius || waypoint_reached_by_rtk)
                {
                    break;
                }

                if(consumeSafetyReplanRequest())
                {
                    double replan_robot_yaw = 0.0;
                    const bool have_replan_robot_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, replan_robot_yaw);
                    move_base_msgs::MoveBaseGoal replanned_goal = buildGoal(
                        have_prev_point,
                        map_prev,
                        navigation_map_point,
                        !final_point,
                        map_next,
                        final_point,
                        preview_goal_sent,
                        have_replan_robot_yaw,
                        replan_robot_yaw);
                    ac.sendGoal(replanned_goal);
                    last_auto_replan_time = ros::Time::now();
                    ROS_WARN(
                        "Safety avoidance requested replan. Resent waypoint %d/%d so move_base replans from the current robot pose.",
                        currentWaypointIndex,
                        totalWaypoints);
                }
                else if(shouldAutoReplanCurrentGoal())
                {
                    double replan_robot_yaw = 0.0;
                    const bool have_replan_robot_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, replan_robot_yaw);
                    move_base_msgs::MoveBaseGoal refreshed_goal = buildGoal(
                        have_prev_point,
                        map_prev,
                        navigation_map_point,
                        !final_point,
                        map_next,
                        final_point,
                        preview_goal_sent,
                        have_replan_robot_yaw,
                        replan_robot_yaw);
                    ac.sendGoal(refreshed_goal);
                    ROS_INFO_THROTTLE(
                        5.0,
                        "Refreshing waypoint %d/%d goal so move_base redraws the plan from the current robot pose.",
                        currentWaypointIndex,
                        totalWaypoints);
                }

                if(ac.waitForResult(ros::Duration(0.1)))
                {
                    break;
                }
            }

            if(waypoint_reached_by_radius || waypoint_reached_by_rtk)
            {
                reachedWaypoints++;
                publishReachedWaypointIndex(pubWaypointReachedIndex, currentWaypointIndex);
                if(!marker_turned_green)
                {
                    publishReachedWaypointMarker(pubWaypointMarkers, map_point, currentWaypointIndex);
                }
                waypoint_reached = true;
                break;
            }

            if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                if(navigation_goal_is_virtual)
                {
                    navigation_failure_retry_count = 0;
                    have_navigation_override = false;
                    ROS_INFO(
                        "Reached virtual subgoal for waypoint %d/%d. Re-centering the rolling costmap and continuing toward the real waypoint.",
                        currentWaypointIndex,
                        totalWaypoints);
                    continue;
                }

                if(navigation_goal_is_proxy)
                {
                    have_navigation_override = false;
                }

                if(rtk_arrival_enabled)
                {
                    std::string precise_rtk_reason;
                    std::string degraded_gnss_reason;
                    const bool precise_rtk_available =
                        latestRtkFixIsUsable(precise_rtk_reason);
                    const bool degraded_gnss_available =
                        degraded_gnss_arrival_enabled &&
                        !precise_rtk_available &&
                        latestGnssFixIsUsable(degraded_gnss_reason);
                    if(degraded_gnss_available)
                    {
                        reachedWaypoints++;
                        publishReachedWaypointIndex(
                            pubWaypointReachedIndex,
                            currentWaypointIndex);
                        if(!marker_turned_green)
                        {
                            publishReachedWaypointMarker(
                                pubWaypointMarkers,
                                map_point,
                                currentWaypointIndex);
                        }
                        ROS_WARN(
                            "Accepted move_base completion for waypoint %d/%d using RTK FLOAT/GPS-normal fallback because precise RTK is unavailable: %s.",
                            currentWaypointIndex,
                            totalWaypoints,
                            precise_rtk_reason.c_str());
                        waypoint_reached = true;
                        break;
                    }

                    double rtk_distance = 0.0;
                    geometry_msgs::PointStamped corrected_map_point;
                    if(buildRtkCorrectedMapWaypoint(
                           tf_listener,
                           latiGoal,
                           longiGoal,
                           corrected_map_point,
                           rtk_distance))
                    {
                        active_map_point = corrected_map_point;
                        have_navigation_override = false;
                        const double active_arrival_radius =
                            rtkArrivalRadiusForWaypoint(currentWaypointIndex, totalWaypoints);
                        ROS_WARN(
                            "move_base reported waypoint %d/%d reached, but RTK distance is %.3f m (> %.3f m or hold time not met). Sending an RTK-relative corrected map goal at x=%.3f y=%.3f; waypoint will not advance.",
                            currentWaypointIndex,
                            totalWaypoints,
                            rtk_distance,
                            active_arrival_radius,
                            active_map_point.point.x,
                            active_map_point.point.y);
                    }
                    else
                    {
                        ROS_WARN(
                            "move_base reported waypoint %d/%d reached, but no usable RTK confirmation is available. Retrying the same goal; waypoint will not advance.",
                            currentWaypointIndex,
                            totalWaypoints);
                    }
                    publishStop(pubRecoveryCmd);
                    ros::Duration(rtk_goal_retry_delay).sleep();
                    continue;
                }

                reachedWaypoints++;
                publishReachedWaypointIndex(pubWaypointReachedIndex, currentWaypointIndex);
                if(!marker_turned_green)
                {
                    publishReachedWaypointMarker(pubWaypointMarkers, map_point, currentWaypointIndex);
                }
                ROS_INFO("Reached waypoint %d/%d", currentWaypointIndex, totalWaypoints);
                waypoint_reached = true;
                break;
            }

            const std::string move_base_text = ac.getState().getText();
            const bool move_base_connection_lost =
                ac.getState() == actionlib::SimpleClientGoalState::LOST;
            const bool oscillation_abort =
                (ac.getState() == actionlib::SimpleClientGoalState::ABORTED) &&
                (move_base_text.find("oscillat") != std::string::npos);

            if(oscillation_recovery_enabled &&
               oscillation_abort &&
               recovery_attempt_count < oscillation_recovery_max_attempts)
            {
                recovery_attempt_count++;
                ROS_WARN(
                    "Waypoint %d/%d aborted due to oscillation. Starting custom recovery attempt %d/%d.",
                    currentWaypointIndex,
                    totalWaypoints,
                    recovery_attempt_count,
                    oscillation_recovery_max_attempts);
                ac.cancelAllGoals();
                const bool recovery_ok = performOscillationRecovery(tf_listener, pubRecoveryCmd, recovery_attempt_count);
                if(recovery_ok)
                {
                    ROS_INFO("Custom oscillation recovery finished. Retrying waypoint %d/%d.", currentWaypointIndex, totalWaypoints);
                    continue;
                }
                ROS_WARN("Custom oscillation recovery did not complete cleanly. Falling back to normal failure handling.");
            }

            const bool retryable_navigation_failure =
                isRetryableMoveBaseFailure(ac.getState(), move_base_text);
            if(navigation_failure_retry_enabled &&
               retryable_navigation_failure &&
               retryLimitAllowsAnotherAttempt(navigation_failure_retry_count))
            {
                navigation_failure_retry_count++;
                publishStop(pubRecoveryCmd);
                have_navigation_override = false;

                if(move_base_connection_lost &&
                   !waitForMoveBaseReconnect(ac, pubRecoveryCmd))
                {
                    if(waitForNavigationRetry(pubRecoveryCmd))
                    {
                        continue;
                    }
                    break;
                }

                const bool proxy_allowed_for_stage =
                    navigation_goal_is_virtual || !final_point;
                if(blocked_waypoint_proxy_enabled &&
                   proxy_allowed_for_stage &&
                   navigation_failure_retry_count >= blocked_waypoint_proxy_after_retries)
                {
                    geometry_msgs::PointStamped proxy_goal;
                    if(findReachableProxyGoal(
                           makePlanClient,
                           tf_listener,
                           navigation_proxy_anchor_point,
                           proxy_search_round,
                           proxy_goal))
                    {
                        navigation_override_point = proxy_goal;
                        navigation_override_anchor_point = navigation_proxy_anchor_point;
                        navigation_override_is_virtual = navigation_goal_is_virtual;
                        have_navigation_override = true;
                    }
                    proxy_search_round++;
                }

                ROS_WARN(
                    "Waypoint %d/%d temporarily blocked (move_base: %s). Holding zero velocity for %.1f s, then retrying%s. Retry %d%s.",
                    currentWaypointIndex,
                    totalWaypoints,
                    move_base_text.c_str(),
                    navigation_failure_retry_delay,
                    have_navigation_override ? " with a reachable proxy" : " the same navigation stage",
                    navigation_failure_retry_count,
                    navigation_failure_max_retries <= 0 ? " (unlimited)" : "");
                if(waitForNavigationRetry(pubRecoveryCmd))
                {
                    continue;
                }
                break;
            }

            ROS_ERROR(
                "Failed to reach waypoint %d/%d. move_base state: %s. %s",
                currentWaypointIndex,
                totalWaypoints,
                ac.getState().toString().c_str(),
                move_base_text.c_str());
            ROS_ERROR("GPS waypoint unreachable.");
            ROS_INFO("Exiting node...");
            std_msgs::Bool node_ended;
            // False prevents a failed/blocked route from being reported as complete.
            node_ended.data = false;
            pubWaypointNodeEnded.publish(node_ended);
            ros::shutdown();
            return 0;
        }
    } // End for loop iterating through waypoint vector

    if(return_to_start_enabled && totalWaypoints > 1 && reachedWaypoints == totalWaypoints)
    {
        const double latiReturn = waypointVect.front().first;
        const double longiReturn = waypointVect.front().second;
        const double latiReturnNext = waypointVect[1].first;
        const double longiReturnNext = waypointVect[1].second;

        ROS_INFO("Completed waypoint list. Returning to waypoint 1/%d before finishing.", totalWaypoints);

        const geometry_msgs::PointStamped map_return_prev = map_point;
        if(!resolveWaypointGoalPoint(
               tf_listener,
               0,
               latiReturn,
               longiReturn,
               map_point) ||
           !resolveWaypointGoalPoint(
               tf_listener,
               1,
               latiReturnNext,
               longiReturnNext,
               map_next))
        {
            ROS_ERROR(
                "Return waypoint cannot be transformed from latitude/longitude into %s.",
                goal_frame.c_str());
            std_msgs::Bool node_ended;
            node_ended.data = false;
            pubWaypointNodeEnded.publish(node_ended);
            ros::shutdown();
            return 0;
        }

        ROS_INFO(
            "Return waypoint 1/%d transformed in %s frame: x=%.3f y=%.3f",
            totalWaypoints,
            goal_frame.c_str(),
            map_point.point.x,
            map_point.point.y);

        bool returned_to_start = false;
        if(direct_waypoint_drive_enabled)
        {
            ac.cancelAllGoals();
            ROS_INFO("Returning to waypoint 1/%d with direct waypoint drive.", totalWaypoints);
            returned_to_start = driveDirectToWaypoint(
                tf_listener,
                pubRecoveryCmd,
                pubWaypointMarkers,
                map_point,
                1,
                totalWaypoints);

            if(returned_to_start)
            {
                ROS_INFO("Returned to waypoint 1/%d with direct waypoint drive.", totalWaypoints);
            }
            else
            {
                ROS_ERROR("Direct waypoint drive failed while returning to waypoint 1/%d.", totalWaypoints);
                std_msgs::Bool node_ended;
                node_ended.data = false;
                pubWaypointNodeEnded.publish(node_ended);
                ros::shutdown();
            }
        }
        else
        {
            int return_recovery_attempt_count = 0;
            int return_navigation_failure_retry_count = 0;
            while(ros::ok())
            {
                double current_robot_yaw = 0.0;
                const bool have_current_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, current_robot_yaw);
                geometry_msgs::PointStamped return_navigation_point = map_point;
                double return_actual_distance = 0.0;
                const bool return_goal_is_virtual = buildVirtualSubgoal(
                    tf_listener,
                    map_point,
                    return_navigation_point,
                    return_actual_distance);
                if(return_goal_is_virtual)
                {
                    ROS_INFO(
                        "Return waypoint is %.1f m away; sending virtual return subgoal %.1f m ahead at x=%.3f y=%.3f.",
                        return_actual_distance,
                        virtual_subgoal_max_distance,
                        return_navigation_point.point.x,
                        return_navigation_point.point.y);
                }
                move_base_msgs::MoveBaseGoal return_goal = buildGoal(
                    true,
                    map_return_prev,
                    return_navigation_point,
                    true,
                    map_next,
                    false,
                    false,
                    have_current_yaw,
                    current_robot_yaw);
                ROS_INFO(
                    "Sending %s to waypoint 1/%d at x=%.3f y=%.3f",
                    return_goal_is_virtual ? "virtual return subgoal" : "return goal",
                    totalWaypoints,
                    return_navigation_point.point.x,
                    return_navigation_point.point.y);
                ac.sendGoal(return_goal);
                last_auto_replan_time = ros::Time::now();
                while(ros::ok())
                {
                    ros::spinOnce();
                    publishPreferredAvoidanceTurn(
                        pubPreferredAvoidanceTurn,
                        tf_listener,
                        return_navigation_point,
                        return_goal_is_virtual ? return_navigation_point : map_next,
                        return_goal_is_virtual,
                        false);

                    if(consumeSafetyReplanRequest())
                    {
                        double replan_robot_yaw = 0.0;
                        const bool have_replan_robot_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, replan_robot_yaw);
                        move_base_msgs::MoveBaseGoal replanned_return_goal = buildGoal(
                            true,
                            map_return_prev,
                            return_navigation_point,
                            true,
                            map_next,
                            false,
                            false,
                            have_replan_robot_yaw,
                            replan_robot_yaw);
                        ac.sendGoal(replanned_return_goal);
                        last_auto_replan_time = ros::Time::now();
                        ROS_WARN(
                            "Safety avoidance requested replan. Resent return goal to waypoint 1/%d from the current robot pose.",
                            totalWaypoints);
                    }
                    else if(shouldAutoReplanCurrentGoal())
                    {
                        double replan_robot_yaw = 0.0;
                        const bool have_replan_robot_yaw = tryGetRobotYawInFrame(tf_listener, goal_frame, replan_robot_yaw);
                        move_base_msgs::MoveBaseGoal refreshed_return_goal = buildGoal(
                            true,
                            map_return_prev,
                            return_navigation_point,
                            true,
                            map_next,
                            false,
                            false,
                            have_replan_robot_yaw,
                            replan_robot_yaw);
                        ac.sendGoal(refreshed_return_goal);
                        ROS_INFO_THROTTLE(
                            5.0,
                            "Refreshing return goal to waypoint 1/%d so move_base redraws the plan from the current robot pose.",
                            totalWaypoints);
                    }

                    if(ac.waitForResult(ros::Duration(0.1)))
                    {
                        break;
                    }
                }

                if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    if(return_goal_is_virtual)
                    {
                        return_navigation_failure_retry_count = 0;
                        ROS_INFO(
                            "Reached virtual return subgoal. Re-centering the rolling costmap and continuing to waypoint 1/%d.",
                            totalWaypoints);
                        continue;
                    }
                    ROS_INFO("Returned to waypoint 1/%d", totalWaypoints);
                    returned_to_start = true;
                    break;
                }

                const std::string move_base_text = ac.getState().getText();
                const bool move_base_connection_lost =
                    ac.getState() == actionlib::SimpleClientGoalState::LOST;
                const bool oscillation_abort =
                    (ac.getState() == actionlib::SimpleClientGoalState::ABORTED) &&
                    (move_base_text.find("oscillat") != std::string::npos);

                if(oscillation_recovery_enabled &&
                   oscillation_abort &&
                   return_recovery_attempt_count < oscillation_recovery_max_attempts)
                {
                    return_recovery_attempt_count++;
                    ROS_WARN(
                        "Return to waypoint 1/%d aborted due to oscillation. Starting custom recovery attempt %d/%d.",
                        totalWaypoints,
                        return_recovery_attempt_count,
                        oscillation_recovery_max_attempts);
                    ac.cancelAllGoals();
                    const bool recovery_ok = performOscillationRecovery(tf_listener, pubRecoveryCmd, return_recovery_attempt_count);
                    if(recovery_ok)
                    {
                        ROS_INFO("Custom oscillation recovery finished. Retrying return to waypoint 1/%d.", totalWaypoints);
                        continue;
                    }
                    ROS_WARN("Custom oscillation recovery did not complete cleanly during return-to-start. Falling back to normal failure handling.");
                }

                const bool retryable_navigation_failure =
                    isRetryableMoveBaseFailure(ac.getState(), move_base_text);
                if(navigation_failure_retry_enabled &&
                   retryable_navigation_failure &&
                   retryLimitAllowsAnotherAttempt(
                       return_navigation_failure_retry_count))
                {
                    return_navigation_failure_retry_count++;
                    publishStop(pubRecoveryCmd);
                    if(move_base_connection_lost &&
                       !waitForMoveBaseReconnect(ac, pubRecoveryCmd))
                    {
                        if(waitForNavigationRetry(pubRecoveryCmd))
                        {
                            continue;
                        }
                        break;
                    }
                    ROS_WARN(
                        "Return to waypoint 1/%d temporarily blocked (move_base: %s). Holding zero velocity for %.1f s, then retrying. Retry %d%s.",
                        totalWaypoints,
                        move_base_text.c_str(),
                        navigation_failure_retry_delay,
                        return_navigation_failure_retry_count,
                        navigation_failure_max_retries <= 0 ? " (unlimited)" : "");
                    if(waitForNavigationRetry(pubRecoveryCmd))
                    {
                        continue;
                    }
                    break;
                }

                ROS_ERROR(
                    "Failed to return to waypoint 1/%d. move_base state: %s. %s",
                    totalWaypoints,
                    ac.getState().toString().c_str(),
                    move_base_text.c_str());
                ROS_ERROR("GPS waypoint return-to-start unreachable.");
                ROS_INFO("Exiting node...");

                std_msgs::Bool node_ended;
                node_ended.data = false;
                pubWaypointNodeEnded.publish(node_ended);
                ros::shutdown();
                return 0;
            }
        }

        if(!returned_to_start)
        {
            return 0;
        }

        if(return_heading_pid_enabled)
        {
            if(have_initial_robot_yaw)
            {
                ac.cancelAllGoals();
                publishStop(pubRecoveryCmd);
                ros::Duration(0.2).sleep();
                const bool heading_aligned = alignYawToTargetPID(
                    tf_listener,
                    pubRecoveryCmd,
                    goal_frame,
                    initial_robot_yaw);
                if(!heading_aligned)
                {
                    ROS_WARN("Return heading alignment did not fully converge, but waypoint following will finish.");
                }
            }
            else
            {
                ROS_WARN("Return heading PID skipped because the initial robot yaw was not available.");
            }
        }
    }

    if(!ros::ok() || reachedWaypoints != totalWaypoints)
    {
        ROS_WARN(
            "Waypoint controller ended before route completion: reached %d/%d waypoint(s). Completion will not be published.",
            reachedWaypoints,
            totalWaypoints);
        if(ros::ok())
        {
            std_msgs::Bool node_ended;
            node_ended.data = false;
            pubWaypointNodeEnded.publish(node_ended);
        }
        return 0;
    }

    ROS_INFO("Final status: reached %d/%d waypoint(s).", reachedWaypoints, totalWaypoints);
    if(return_to_start_enabled && totalWaypoints > 1)
    {
        ROS_INFO("Waypoint following complete: %d/%d waypoint(s) reached, returned to waypoint 1.", reachedWaypoints, totalWaypoints);
    }
    else
    {
        ROS_INFO("Waypoint following complete: %d/%d waypoint(s) reached.", reachedWaypoints, totalWaypoints);
    }
    ROS_INFO("Warthog has reached all of its goals!!!\n");
    ROS_INFO("Ending node...");

    // Notify joy_launch_control that waypoint following is complete
    std_msgs::Bool node_ended;
    node_ended.data = true;
    pubWaypointNodeEnded.publish(node_ended);

    ros::shutdown();
    ros::spin();
    return 0;
}
