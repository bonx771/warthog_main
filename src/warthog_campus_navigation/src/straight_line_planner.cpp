// Global planner for detailed waypoints: a straight line from the robot to the
// goal. It never reads the costmap; the local planner alone avoids obstacles.
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>
#include <algorithm>
#include <cmath>

namespace warthog_campus_navigation {
class StraightLinePlanner : public nav_core::BaseGlobalPlanner {
 public:
  void initialize(std::string name,costmap_2d::Costmap2DROS* costmap) override {
    ros::NodeHandle nh("~/"+name);
    if(costmap) frame_=costmap->getGlobalFrameID();
    nh.param("point_spacing",spacing_,0.25);
    if(!(spacing_>=0.02)) spacing_=0.25;
    publisher_=nh.advertise<nav_msgs::Path>("plan",1,true);
    ROS_INFO("StraightLinePlanner: straight path to each waypoint in %s, costmap is not used",frame_.c_str());
  }
  bool makePlan(const geometry_msgs::PoseStamped& start,const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override {
    plan.clear();
    if(start.header.frame_id!=goal.header.frame_id) {
      ROS_ERROR_THROTTLE(2.0,"StraightLinePlanner: start is in %s but goal is in %s",
                         start.header.frame_id.c_str(),goal.header.frame_id.c_str());
      return false;
    }
    const double x=start.pose.position.x,y=start.pose.position.y;
    const double dx=goal.pose.position.x-x,dy=goal.pose.position.y-y,length=std::hypot(dx,dy);
    if(!std::isfinite(length)||length>1e5) return false;
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id=goal.header.frame_id;pose.header.stamp=ros::Time::now();
    const double yaw=std::atan2(dy,dx);
    pose.pose.orientation.z=std::sin(yaw/2);pose.pose.orientation.w=std::cos(yaw/2);
    const int n=std::max(1,static_cast<int>(std::ceil(length/spacing_)));
    plan.reserve(n+1);
    for(int i=0;i<=n;++i) {
      pose.pose.position.x=x+dx*i/n;pose.pose.position.y=y+dy*i/n;plan.push_back(pose);
    }
    plan.back().pose.orientation=goal.pose.orientation;
    nav_msgs::Path message;message.header=pose.header;message.poses=plan;publisher_.publish(message);
    return true;
  }
 private:
  std::string frame_="map";double spacing_=0.25;ros::Publisher publisher_;
};
}  // namespace warthog_campus_navigation
PLUGINLIB_EXPORT_CLASS(warthog_campus_navigation::StraightLinePlanner,nav_core::BaseGlobalPlanner)
