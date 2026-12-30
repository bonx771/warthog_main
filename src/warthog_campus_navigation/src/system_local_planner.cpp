// Runs the localPlanner / pathFollower pair of system_campus_outdoor.launch
// under move_base. The end of the global plan (map frame, moved by GNSS) is sent
// as their way point in the odom frame, and their velocity is returned to
// move_base. Obstacle avoidance happens only in localPlanner. While the goal
// sender publishes an aim (around the corners of the route), that is sent instead
// of the goal; whether the goal is reached never depends on it.
#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_core/base_local_planner.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <algorithm>
#include <cmath>
#include <mutex>

namespace warthog_campus_navigation {
class SystemLocalPlanner : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string name,tf2_ros::Buffer* tf,costmap_2d::Costmap2DROS* costmap) override {
    if(initialized_) return;
    if(!tf||!costmap) throw std::invalid_argument("SystemLocalPlanner requires TF and a costmap");
    tf_=tf;costmap_=costmap;
    ros::NodeHandle nh("~/"+name),root;
    std::string way_point="/campus_3d/way_point",command="/campus_3d/local_planner/cmd_vel";
    nh.param("way_point_topic",way_point,way_point);nh.param("command_topic",command,command);
    nh.param("xy_goal_tolerance",tolerance_,0.30);
    nh.param("settled_goal_tolerance",settled_tolerance_,0.45);nh.param("command_timeout",timeout_,0.30);
    if(!(tolerance_>0)||!(timeout_>0)||settled_tolerance_<tolerance_) throw std::invalid_argument("Invalid SystemLocalPlanner limits");
    way_point_pub_=root.advertise<geometry_msgs::PointStamped>(way_point,1);
    status_pub_=nh.advertise<std_msgs::String>("status",1,true);
    command_sub_=root.subscribe<geometry_msgs::TwistStamped>(command,1,[this](const geometry_msgs::TwistStampedConstPtr& m) {
      std::lock_guard<std::mutex> lock(mutex_);command_=m->twist;received_=ros::Time::now();
    },ros::VoidConstPtr(),ros::TransportHints().tcpNoDelay());
    // A goal can be replaced while the plan of the previous one is still being
    // delivered; that old plan must not report the new goal as reached. The goal
    // message can be late too, so a plan end also has to stand for 0.3 s.
    std::string goal_topic="/move_base/current_goal";nh.param("goal_topic",goal_topic,goal_topic);
    goal_sub_=root.subscribe<geometry_msgs::PoseStamped>(goal_topic,1,[this](const geometry_msgs::PoseStampedConstPtr& m) {
      std::lock_guard<std::mutex> lock(mutex_);current_goal_=*m;have_current_goal_=true;});
    std::string aim_topic;nh.param("aim_topic",aim_topic,aim_topic);
    if(!aim_topic.empty()) aim_sub_=root.subscribe<geometry_msgs::PointStamped>(aim_topic,1,[this](const geometry_msgs::PointStampedConstPtr& m) {
      std::lock_guard<std::mutex> lock(mutex_);aim_.header=m->header;aim_.pose.position=m->point;aim_.pose.orientation.w=1;aim_received_=ros::Time::now();});
    // Without an active goal localPlanner must not keep heading for the last
    // one: give it the robot position, so the next goal starts from standstill.
    hold_timer_=root.createTimer(ros::Duration(0.1),[this](const ros::TimerEvent&) {
      {std::lock_guard<std::mutex> lock(mutex_);if((ros::Time::now()-active_).toSec()<=0.3) return;}
      geometry_msgs::PoseStamped robot;
      if(costmap_->getRobotPose(robot)) publishWayPoint(robot);
    });
    initialized_=true;
    ROS_INFO("SystemLocalPlanner: way point %s, velocity %s",way_point.c_str(),command.c_str());
  }
  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    if(!initialized_||plan.empty()) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& end=plan.back();
    if(!have_goal_||end.header.frame_id!=goal_.header.frame_id||
       std::hypot(end.pose.position.x-goal_.pose.position.x,end.pose.position.y-goal_.pose.position.y)>0.01)
      goal_changed_=ros::Time::now();
    goal_=end;have_goal_=true;return true;
  }
  bool computeVelocityCommands(geometry_msgs::Twist& cmd) override {
    cmd=geometry_msgs::Twist();
    geometry_msgs::PoseStamped robot,goal;
    if(!locate(&robot,&goal)) return hold("missing_transform");
    {std::lock_guard<std::mutex> lock(mutex_);active_=ros::Time::now();}
    geometry_msgs::PoseStamped aim;
    publishWayPoint(findAim(robot.header.frame_id,&aim)?aim:goal);
    geometry_msgs::Twist latest;ros::Time received;
    {std::lock_guard<std::mutex> lock(mutex_);latest=command_;received=received_;}
    if(received.isZero()||(ros::Time::now()-received).toSec()>timeout_) return hold("local_planner_silent");
    if(!std::isfinite(latest.linear.x)||!std::isfinite(latest.angular.z)) return hold("invalid_command");
    cmd.linear.x=latest.linear.x;cmd.angular.z=latest.angular.z;
    if(std::abs(cmd.linear.x)>0.01||std::abs(cmd.angular.z)>0.01) moving_=ros::Time::now();
    report("tracking");
    return true;
  }
  bool isGoalReached() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if((ros::Time::now()-goal_changed_).toSec()<0.3) return false;
      if(have_goal_&&have_current_goal_&&goal_.header.frame_id==current_goal_.header.frame_id&&
         std::hypot(goal_.pose.position.x-current_goal_.pose.position.x,
                    goal_.pose.position.y-current_goal_.pose.position.y)>0.01) return false;
    }
    geometry_msgs::PoseStamped robot,goal;
    if(!locate(&robot,&goal)) return false;
    const double distance=std::hypot(goal.pose.position.x-robot.pose.position.x,
                                     goal.pose.position.y-robot.pose.position.y);
    // pathFollower stops by itself about 0.3 m from the goal, sometimes just
    // outside tolerance_. Standing still there for 0.5 s is also an arrival.
    const ros::Time still=std::max(moving_,goal_changed_);
    return distance<=tolerance_||
           (distance<=settled_tolerance_&&(ros::Time::now()-still).toSec()>0.5);
  }
 private:
  // A blocked path or a short dropout means "wait", never "abort the route":
  // zero velocity is a valid command, so move_base keeps the goal.
  bool hold(const std::string& reason) {
    ROS_WARN_THROTTLE(2.0,"SystemLocalPlanner holding zero: %s",reason.c_str());report(reason);return true;
  }
  void report(const std::string& text) {
    if(text==last_status_) return;
    last_status_=text;std_msgs::String m;m.data=text;status_pub_.publish(m);
  }
  // Both in the local costmap frame (odom). The goal is transformed with the
  // newest map->odom every time, so a GNSS correction moves it immediately.
  bool locate(geometry_msgs::PoseStamped* robot,geometry_msgs::PoseStamped* goal) {
    if(!initialized_) return false;
    geometry_msgs::PoseStamped source;
    {std::lock_guard<std::mutex> lock(mutex_);if(!have_goal_) return false;source=goal_;}
    if(!costmap_->getRobotPose(*robot)) return false;
    source.header.stamp=ros::Time(0);
    try {tf_->transform(source,*goal,robot->header.frame_id,ros::Duration(0.05));}
    catch(const tf2::TransformException& e) {ROS_WARN_THROTTLE(2.0,"SystemLocalPlanner: %s",e.what());return false;}
    return std::isfinite(goal->pose.position.x)&&std::isfinite(goal->pose.position.y);
  }
  bool findAim(const std::string& frame,geometry_msgs::PoseStamped* aim) {
    geometry_msgs::PoseStamped source;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(aim_received_.isZero()||std::abs((ros::Time::now()-aim_received_).toSec())>0.5) return false;
      source=aim_;
    }
    source.header.stamp=ros::Time(0);
    try {tf_->transform(source,*aim,frame,ros::Duration(0.05));}
    catch(const tf2::TransformException& e) {ROS_WARN_THROTTLE(2.0,"SystemLocalPlanner: %s",e.what());return false;}
    return std::isfinite(aim->pose.position.x)&&std::isfinite(aim->pose.position.y);
  }
  void publishWayPoint(const geometry_msgs::PoseStamped& pose) {
    geometry_msgs::PointStamped m;m.header.frame_id=pose.header.frame_id;m.header.stamp=ros::Time::now();
    m.point=pose.pose.position;way_point_pub_.publish(m);
  }
  bool initialized_=false,have_goal_=false,have_current_goal_=false;double tolerance_=0.30,settled_tolerance_=0.45,timeout_=0.30;
  tf2_ros::Buffer* tf_=nullptr;costmap_2d::Costmap2DROS* costmap_=nullptr;
  std::mutex mutex_;geometry_msgs::PoseStamped goal_,current_goal_,aim_;geometry_msgs::Twist command_;
  ros::Time received_,active_,goal_changed_,moving_,aim_received_;std::string last_status_;
  ros::Publisher way_point_pub_,status_pub_;ros::Subscriber command_sub_,goal_sub_,aim_sub_;ros::Timer hold_timer_;
};
}  // namespace warthog_campus_navigation
PLUGINLIB_EXPORT_CLASS(warthog_campus_navigation::SystemLocalPlanner,nav_core::BaseLocalPlanner)
