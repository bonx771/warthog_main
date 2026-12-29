#pragma once
#include <warthog_campus_navigation/campus_core.h>
#include <nav_core/base_local_planner.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <mutex>

namespace warthog_campus_navigation {
class CampusLocalPlanner : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string name,tf2_ros::Buffer* tf,costmap_2d::Costmap2DROS* map) override;
  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override;
  bool computeVelocityCommands(geometry_msgs::Twist& command) override;
  bool isGoalReached() override;
 private:
  bool stopped(geometry_msgs::Twist& command,const std::string& reason,bool valid=false);
  bool goalReached(const geometry_msgs::PoseStamped& robot,const geometry_msgs::PoseStamped& goal) const;
  void publishPlan(const std::vector<geometry_msgs::PoseStamped>& plan);
  void publishDiagnostic(const std::string& fields);
  tf2_ros::Buffer* tf_=nullptr;
  costmap_2d::Costmap2DROS* costmap_=nullptr;
  ros::Subscriber terrain_sub_,state_sub_,imu_sub_,odom_sub_,ready_sub_;
  ros::Publisher global_pub_,local_pub_,status_pub_,diagnostic_pub_;
  std::mutex mutex_;
  sensor_msgs::PointCloud2ConstPtr terrain_;
  nav_msgs::OdometryConstPtr state_,odom_;
  sensor_msgs::ImuConstPtr imu_;
  std::vector<geometry_msgs::PoseStamped> plan_;
  std::vector<Primitive> primitives_;
  Config grid_cfg_;
  SearchConfig search_cfg_;
  Selection previous_selection_;
  std::vector<Pose> previous_odom_path_;
  std::string previous_path_frame_;
  unsigned long goal_revision_=0,applied_goal_revision_=0,path_switches_=0;
  double switch_improvement_ratio_=0.12,switch_improvement_min_=0.04;
  ros::WallTime compute_started_;
  double command_gap_ms_=0;
  bool initialized_=false,ready_=false,require_ready_=true;
  double max_speed_=0.5,max_yaw_rate_=0.5,max_accel_=0.4,max_yaw_accel_=0.7;
  double lookahead_=0.8,subgoal_distance_=3.0,stop_distance_=0.30,slow_distance_=1.2;
  double yaw_gain_=2.5,drive_angle_=0.1;
  double sensor_timeout_=0.5,terrain_timeout_=0.5;
  double incl_stop_=30*kPi/180,incl_slow_=15*kPi/180,incl_rate_=60*kPi/180;
  double previous_linear_=0,previous_angular_=0;
  bool previous_reverse_=false;
  ros::Time last_command_,stop_until_,switch_time_;
  double stop_hold_=5.0,switch_hold_=1.0;
};
}  // namespace warthog_campus_navigation
