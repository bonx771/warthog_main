#include <warthog_campus_navigation/campus_local_planner.h>
#include <warthog_campus_navigation/ros_utils.h>
#include <costmap_2d/costmap_2d.h>
#include <pluginlib/class_list_macros.h>
#include <ros/package.h>
#include <tf2/utils.h>
#include <sstream>
#include <iomanip>

namespace warthog_campus_navigation {
void CampusLocalPlanner::initialize(std::string name,tf2_ros::Buffer* tf,costmap_2d::Costmap2DROS* map) {
  if(initialized_) return;
  if(!tf||!map) throw std::invalid_argument("CampusLocalPlanner requires TF and a costmap");
  tf_=tf; costmap_=map;
  ros::NodeHandle nh("~/"+name);
  grid_cfg_=readConfig(nh);
  // Validate configuration before the first sensor callback.
  TerrainGrid validation(grid_cfg_);
  nh.param("max_speed",max_speed_,max_speed_); nh.param("max_yaw_rate",max_yaw_rate_,max_yaw_rate_);
  nh.param("max_accel",max_accel_,max_accel_); nh.param("max_yaw_accel",max_yaw_accel_,max_yaw_accel_);
  nh.param("lookahead_distance",lookahead_,lookahead_); nh.param("subgoal_distance",subgoal_distance_,subgoal_distance_);
  nh.param("xy_goal_tolerance",stop_distance_,stop_distance_); nh.param("slow_distance",slow_distance_,slow_distance_);
  nh.param("yaw_rate_gain",yaw_gain_,yaw_gain_); nh.param("drive_angle",drive_angle_,drive_angle_);
  nh.param("sensor_timeout",sensor_timeout_,sensor_timeout_); nh.param("terrain_timeout",terrain_timeout_,terrain_timeout_);
  nh.param("require_navigation_ready",require_ready_,require_ready_);
  nh.param("two_way_drive",search_cfg_.two_way,search_cfg_.two_way);
  nh.param("path_scale",search_cfg_.path_scale,search_cfg_.path_scale);
  nh.param("min_path_scale",search_cfg_.min_path_scale,search_cfg_.min_path_scale);
  nh.param("path_scale_step",search_cfg_.scale_step,search_cfg_.scale_step);
  nh.param("adjacent_range",search_cfg_.adjacent_range,search_cfg_.adjacent_range);
  nh.param("min_path_range",search_cfg_.min_path_range,search_cfg_.min_path_range);
  nh.param("max_candidates",search_cfg_.max_candidates,search_cfg_.max_candidates);
  nh.param("path_switch_improvement_ratio",switch_improvement_ratio_,switch_improvement_ratio_);
  nh.param("path_switch_improvement_min",switch_improvement_min_,switch_improvement_min_);
  search_cfg_.lookahead=lookahead_;
  nh.param("switch_hold_time",switch_hold_,switch_hold_); nh.param("inclination_stop_hold",stop_hold_,stop_hold_);
  double stop=30,slow=15,rate=60;
  nh.param("inclination_stop_deg",stop,stop); nh.param("inclination_slow_deg",slow,slow);
  nh.param("inclination_rate_deg_s",rate,rate);
  incl_stop_=stop*kPi/180; incl_slow_=slow*kPi/180; incl_rate_=rate*kPi/180;
  if(max_speed_<=0||max_yaw_rate_<=0||max_accel_<=0||max_yaw_accel_<=0||lookahead_<=0||
     subgoal_distance_<=0||stop_distance_<=0||slow_distance_<=stop_distance_||
     search_cfg_.scale_step<=0||search_cfg_.min_path_scale<=0||
     search_cfg_.path_scale<search_cfg_.min_path_scale||sensor_timeout_<=0||terrain_timeout_<=0||
     !std::isfinite(switch_improvement_ratio_)||switch_improvement_ratio_<0||switch_improvement_ratio_>=1||
     !std::isfinite(switch_improvement_min_)||switch_improvement_min_<0)
    throw std::invalid_argument("Invalid campus planner limits");
  std::string path=ros::package::getPath("warthog_campus_navigation")+"/paths/paths.ply";
  nh.param("path_file",path,path); primitives_=loadPrimitives(path);
  std::string terrain="/campus_3d/terrain_map",state="/campus_3d/state_estimation";
  std::string imu="/imu/data_new",odom="/outdoor_waypoint_nav/odometry/filtered";
  std::string ready="/outdoor_waypoint_nav/navigation_ready_obstacle";
  nh.param("terrain_topic",terrain,terrain); nh.param("state_topic",state,state);
  nh.param("imu_topic",imu,imu); nh.param("odom_topic",odom,odom); nh.param("navigation_ready_topic",ready,ready);
  terrain_sub_=nh.subscribe<sensor_msgs::PointCloud2>(terrain,1,[this](const sensor_msgs::PointCloud2ConstPtr& m){
    std::lock_guard<std::mutex> lock(mutex_);terrain_=m;});
  state_sub_=nh.subscribe<nav_msgs::Odometry>(state,1,[this](const nav_msgs::OdometryConstPtr& m){
    std::lock_guard<std::mutex> lock(mutex_);state_=m;});
  imu_sub_=nh.subscribe<sensor_msgs::Imu>(imu,1,[this](const sensor_msgs::ImuConstPtr& m){
    std::lock_guard<std::mutex> lock(mutex_);imu_=m;});
  odom_sub_=nh.subscribe<nav_msgs::Odometry>(odom,1,[this](const nav_msgs::OdometryConstPtr& m){
    std::lock_guard<std::mutex> lock(mutex_);odom_=m;});
  ready_sub_=nh.subscribe<std_msgs::Bool>(ready,1,[this](const std_msgs::BoolConstPtr& m){
    std::lock_guard<std::mutex> lock(mutex_);ready_=m->data;});
  global_pub_=nh.advertise<nav_msgs::Path>("global_plan",1);
  local_pub_=nh.advertise<nav_msgs::Path>("local_plan",1);
  status_pub_=nh.advertise<std_msgs::String>("status",1,true);
  diagnostic_pub_=nh.advertise<std_msgs::String>("diagnostics",1,true);
  initialized_=true;
  ROS_INFO("CampusLocalPlanner loaded %zu campus primitives; fixed footprint %.2f x %.2f m, padding %.2f m",
           primitives_.size(),grid_cfg_.length,grid_cfg_.width,grid_cfg_.padding);
}
void CampusLocalPlanner::publishPlan(const std::vector<geometry_msgs::PoseStamped>& plan) {
  if(plan.empty()) return;
  nav_msgs::Path msg;msg.header=plan.front().header;msg.header.stamp=ros::Time::now();msg.poses=plan;global_pub_.publish(msg);
}
bool CampusLocalPlanner::setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) {
  if(!initialized_||plan.empty()) return false;
  for(const auto& p:plan) if(p.header.frame_id.empty()||!std::isfinite(p.pose.position.x)||!std::isfinite(p.pose.position.y)) return false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool new_goal=plan_.empty() || plan_.back().header.frame_id!=plan.back().header.frame_id ||
      std::hypot(plan_.back().pose.position.x-plan.back().pose.position.x,
                 plan_.back().pose.position.y-plan.back().pose.position.y)>0.05;
    plan_=plan;
    if(new_goal) ++goal_revision_;
  }
  publishPlan(plan);return true;
}
void CampusLocalPlanner::publishDiagnostic(const std::string& fields) {
  std::ostringstream out;out<<std::fixed<<std::setprecision(3)<<fields
      <<" compute_ms="<<(ros::WallTime::now()-compute_started_).toSec()*1000
      <<" command_gap_ms="<<command_gap_ms_<<" path_switches="<<path_switches_;
  std_msgs::String msg;msg.data=out.str();diagnostic_pub_.publish(msg);
}
bool CampusLocalPlanner::stopped(geometry_msgs::Twist& cmd,const std::string& reason,bool valid) {
  cmd=geometry_msgs::Twist();previous_linear_=0;previous_angular_=0;last_command_=ros::Time::now();
  previous_selection_=Selection();previous_odom_path_.clear();
  std_msgs::String status;status.data=reason;status_pub_.publish(status);
  publishDiagnostic("state="+reason+" command_v=0 command_w=0");
  if(!valid) ROS_WARN_THROTTLE(2.0,"Campus planner holding zero: %s",reason.c_str());
  return valid;
}
bool CampusLocalPlanner::goalReached(const geometry_msgs::PoseStamped& robot,const geometry_msgs::PoseStamped& goal) const {
  geometry_msgs::PoseStamped transformed;
  try {
    auto latest=goal;latest.header.stamp=ros::Time(0);
    tf_->transform(latest,transformed,robot.header.frame_id,ros::Duration(0.05));
  } catch(const tf2::TransformException&) {return false;}
  return std::hypot(robot.pose.position.x-transformed.pose.position.x,
                    robot.pose.position.y-transformed.pose.position.y)<=stop_distance_;
}
bool CampusLocalPlanner::isGoalReached() {
  if(!initialized_) return false;
  geometry_msgs::PoseStamped goal;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(plan_.empty()||!odom_||!fresh(odom_->header.stamp,sensor_timeout_)) return false;
    goal=plan_.back();
  }
  geometry_msgs::PoseStamped robot;
  return costmap_->getRobotPose(robot)&&goalReached(robot,goal);
}
bool CampusLocalPlanner::computeVelocityCommands(geometry_msgs::Twist& cmd) {
  compute_started_=ros::WallTime::now();
  cmd=geometry_msgs::Twist();if(!initialized_) return false;
  sensor_msgs::PointCloud2ConstPtr terrain;nav_msgs::OdometryConstPtr state,odom;
  sensor_msgs::ImuConstPtr imu;std::vector<geometry_msgs::PoseStamped> plan;bool ready;unsigned long revision;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    terrain=terrain_;state=state_;imu=imu_;odom=odom_;plan=plan_;ready=ready_;revision=goal_revision_;
  }
  const ros::Time now=ros::Time::now();
  command_gap_ms_=last_command_.isZero()?0:(now-last_command_).toSec()*1000;
  if(require_ready_&&!ready) return stopped(cmd,"localization_not_ready");
  if(!terrain||!state||!imu||!odom||!fresh(terrain->header.stamp,terrain_timeout_,now)||
     !fresh(state->header.stamp,sensor_timeout_,now)||!fresh(imu->header.stamp,sensor_timeout_,now)||
     !fresh(odom->header.stamp,sensor_timeout_,now)) return stopped(cmd,"stale_sensor_data");
  if(plan.empty()) return stopped(cmd,"no_global_plan");
  if(!std::isfinite(odom->twist.twist.linear.x)||!std::isfinite(odom->twist.twist.angular.z)||
     !std::isfinite(imu->angular_velocity.x)||!std::isfinite(imu->angular_velocity.y)||
     !std::isfinite(imu->angular_velocity.z)) return stopped(cmd,"invalid_motion_measurement");
  if(revision!=applied_goal_revision_) {
    applied_goal_revision_=revision;previous_selection_=Selection();previous_odom_path_.clear();
    // A new waypoint must not abruptly reset a moving vehicle's acceleration ramp.
    previous_linear_=clamp(odom->twist.twist.linear.x,-max_speed_,max_speed_);
    previous_angular_=clamp(odom->twist.twist.angular.z,-max_yaw_rate_,max_yaw_rate_);
    last_command_=ros::Time(0);
  }
  geometry_msgs::PoseStamped robot;
  if(!costmap_->getRobotPose(robot)) return stopped(cmd,"missing_robot_tf");
  if(goalReached(robot,plan.back())) return stopped(cmd,"goal_reached",true);
  tf2::Quaternion q;tf2::fromMsg(imu->orientation,q);
  if(!std::isfinite(q.length2())||q.length2()<1e-9||imu->orientation_covariance[0]<0)
    return stopped(cmd,"invalid_imu");
  double roll,pitch,imu_yaw;q.normalize();tf2::Matrix3x3(q).getRPY(roll,pitch,imu_yaw);
  const double inclination=std::max(std::fabs(roll),std::fabs(pitch));
  if(inclination>incl_stop_) stop_until_=now+ros::Duration(stop_hold_);
  if(now<stop_until_) return stopped(cmd,"inclination_stop");
  const double yaw=tf2::getYaw(robot.pose.orientation),cs=std::cos(yaw),sn=std::sin(yaw);
  const std::string frame=robot.header.frame_id;
  std::vector<Point> points,route;
  try {
    points=cloudPoints(*terrain,*tf_,frame);
    for(auto& p:points) {double dx=p.x-robot.pose.position.x,dy=p.y-robot.pose.position.y;p.x=cs*dx+sn*dy;p.y=-sn*dx+cs*dy;}
    geometry_msgs::TransformStamped transform;
    std::string source;
    for(const auto& pose:plan) {
      geometry_msgs::PoseStamped p;
      auto latest=pose;latest.header.stamp=ros::Time(0);
      if(pose.header.frame_id!=frame) {
        if(source!=pose.header.frame_id) {source=pose.header.frame_id;transform=tf_->lookupTransform(frame,source,ros::Time(0),ros::Duration(0.05));}
        tf2::doTransform(latest,p,transform);
      } else p=latest;
      const double dx=p.pose.position.x-robot.pose.position.x,dy=p.pose.position.y-robot.pose.position.y;
      route.push_back({cs*dx+sn*dy,-sn*dx+cs*dy,0,0});
    }
  } catch(const std::exception& e) {return stopped(cmd,std::string("transform_error: ")+e.what());}
  if(points.empty()) return stopped(cmd,"empty_terrain");
  // Prune the traversed part before selecting a lookahead along path arc length.
  size_t nearest=0;double nearest_dis=std::numeric_limits<double>::infinity();
  for(size_t i=0;i<route.size();++i) {double d=std::hypot(route[i].x,route[i].y);if(d<nearest_dis) {nearest_dis=d;nearest=i;}}
  size_t target=nearest;double arc=0;
  while(target+1<route.size()&&arc<subgoal_distance_) {
    arc+=std::hypot(route[target+1].x-route[target].x,route[target+1].y-route[target].y);++target;
  }
  const Point goal=route[target];route.erase(route.begin(),route.begin()+nearest);
  // Score only the nearby route with bounded sampling work, even for long
  // geographic routes. The original full route still owns goal arrival.
  std::vector<Point> reference;
  double reference_arc=0;
  for(size_t i=0;i<route.size();++i) {
    if(i) reference_arc+=std::hypot(route[i].x-route[i-1].x,route[i].y-route[i-1].y);
    if(reference.empty()||std::hypot(route[i].x-reference.back().x,route[i].y-reference.back().y)>=0.18)
      reference.push_back(route[i]);
    if(reference_arc>=search_cfg_.adjacent_range+1.0) break;
  }
  TerrainGrid grid(grid_cfg_);grid.build(points);
  Selection retained;
  double previous_direction=std::numeric_limits<double>::quiet_NaN();
  if(previous_selection_.valid && previous_path_frame_==frame && !previous_odom_path_.empty()) {
    retained=previous_selection_;retained.continuation.clear();retained.path.clear();
    size_t closest=0;double closest_distance=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<previous_odom_path_.size();++i) {
      const double d=std::hypot(previous_odom_path_[i].x-robot.pose.position.x,
                                previous_odom_path_[i].y-robot.pose.position.y);
      if(d<closest_distance){closest=i;closest_distance=d;}
    }
    if(closest_distance<=0.25) for(size_t i=closest;i<previous_odom_path_.size();++i) {
      const auto& p=previous_odom_path_[i];
      const double dx=p.x-robot.pose.position.x,dy=p.y-robot.pose.position.y;
      retained.continuation.push_back({cs*dx+sn*dy,-sn*dx+cs*dy,wrap(p.yaw-yaw)});
    }
    if(retained.continuation.size()>1 &&
       std::hypot(retained.continuation.back().x,retained.continuation.back().y)>lookahead_) {
      retained=evaluatePath(retained,grid,goal,reference,search_cfg_);
      if(retained.valid) {
        Pose old_look=retained.path.back();
        for(const auto& p:retained.path) if(std::hypot(p.x,p.y)>=lookahead_){old_look=p;break;}
        previous_direction=std::atan2(old_look.y,old_look.x);
        retained=evaluatePath(retained,grid,goal,reference,search_cfg_,previous_direction);
      }
    } else retained.valid=false;
  }
  Selection selection=selectPath(primitives_,grid,goal,reference,search_cfg_,previous_direction);
  bool kept_path=false;
  if(retained.valid && (!selection.valid || retained.score-selection.score <=
      std::max(switch_improvement_min_,switch_improvement_ratio_*retained.score))) {
    selection=std::move(retained);kept_path=true;
  }
  if(!selection.valid) return stopped(cmd,"no_traversable_local_path");
  if(selection.reverse!=previous_reverse_) {
    if(!switch_time_.isZero()&&(now-switch_time_).toSec()<switch_hold_) return stopped(cmd,"direction_switch_hold",true);
    if(std::fabs(odom->twist.twist.linear.x)>0.05) return stopped(cmd,"braking_before_direction_switch",true);
    previous_reverse_=selection.reverse;switch_time_=now;
  }
  Pose look=selection.path.back();
  for(const auto& p:selection.path) if(std::hypot(p.x,p.y)>=lookahead_) {look=p;break;}
  double error=wrap(std::atan2(look.y,look.x)+(selection.reverse?kPi:0));
  double angular=clamp(yaw_gain_*error,-max_yaw_rate_,max_yaw_rate_);
  const double distance=std::hypot(route.back().x,route.back().y);
  double speed=max_speed_*clamp(distance/slow_distance_,0,1);
  if(inclination>incl_slow_) speed*=clamp((incl_stop_-inclination)/(incl_stop_-incl_slow_),0.15,1.0);
  if(std::max(std::fabs(imu->angular_velocity.x),std::fabs(imu->angular_velocity.y))>incl_rate_) speed*=0.25;
  // Campus follower: align to the chosen path before applying translation.
  if(std::fabs(error)>drive_angle_) speed=0;
  if(selection.reverse) speed=-speed;
  const double target_speed=speed,target_angular=angular;
  const double dt=last_command_.isZero()?0.1:clamp((now-last_command_).toSec(),0.001,0.2);
  speed=clamp(speed,previous_linear_-max_accel_*dt,previous_linear_+max_accel_*dt);
  angular=clamp(angular,previous_angular_-max_yaw_accel_*dt,previous_angular_+max_yaw_accel_*dt);
  // Check the actual command including inertia/stopping distance, not only a
  // path whose initial direction might differ while the robot is aligning.
  const double measured_speed=odom->twist.twist.linear.x;
  const double measured_yaw=odom->twist.twist.angular.z;
  const double duration=std::max(0.4,std::max(std::fabs(speed),std::fabs(measured_speed))/max_accel_+0.2);
  // Include measured motion during braking and heading transitions; a new
  // goal can reset the command ramp while the physical vehicle is still moving.
  for(const auto& motion: std::vector<std::pair<double,double>>{{speed,angular},{measured_speed,angular},{measured_speed,measured_yaw}})
    for(double t=0;t<=duration;t+=0.05) {
      Pose p;const double v=motion.first,w=motion.second;
      p.yaw=w*t;
      if(std::fabs(w)>1e-6) {p.x=v/w*std::sin(p.yaw);p.y=v/w*(1-std::cos(p.yaw));}
      else p.x=v*t;
      if(!grid.footprintSafe(p)) return stopped(cmd,"command_swept_footprint_blocked");
    }
  if(!fresh(terrain->header.stamp,terrain_timeout_)||!fresh(odom->header.stamp,sensor_timeout_))
    return stopped(cmd,"sensor_data_expired_during_planning");
  cmd.linear.x=speed;cmd.angular.z=angular;
  previous_linear_=speed;previous_angular_=angular;last_command_=now;
  if(previous_selection_.valid && !kept_path &&
     (previous_selection_.group!=selection.group || previous_selection_.rotation!=selection.rotation)) ++path_switches_;
  previous_selection_=selection;previous_path_frame_=frame;previous_odom_path_.clear();
  for(const auto& p:selection.continuation)
    previous_odom_path_.push_back({robot.pose.position.x+cs*p.x-sn*p.y,
                                 robot.pose.position.y+sn*p.x+cs*p.y,wrap(yaw+p.yaw)});
  nav_msgs::Path local;local.header.frame_id=frame;local.header.stamp=now;
  for(const auto& p:selection.path) {
    geometry_msgs::PoseStamped msg;msg.header=local.header;
    msg.pose.position.x=robot.pose.position.x+cs*p.x-sn*p.y;
    msg.pose.position.y=robot.pose.position.y+sn*p.x+cs*p.y;
    tf2::Quaternion orientation;orientation.setRPY(0,0,yaw+p.yaw);msg.pose.orientation=tf2::toMsg(orientation);local.poses.push_back(msg);
  }
  local_pub_.publish(local);publishPlan(plan);
  std::ostringstream diagnostic;diagnostic<<std::fixed<<std::setprecision(4)
      <<"state="<<(std::fabs(error)>drive_angle_?"aligning":"tracking")
      <<" group="<<selection.group<<" primitive="<<selection.primitive
      <<" reverse="<<selection.reverse<<" retained="<<kept_path<<" score="<<selection.score
      <<" heading_error_deg="<<error*180/kPi<<" target_v="<<target_speed<<" target_w="<<target_angular
      <<" command_v="<<speed<<" command_w="<<angular
      <<" measured_v="<<measured_speed<<" measured_w="<<measured_yaw;
  publishDiagnostic(diagnostic.str());
  ROS_INFO_THROTTLE(2.0,"Campus group=%d retained=%d error=%.1f deg v=%.3f w=%.3f compute=%.1f ms",
                    selection.group,kept_path,error*180/kPi,speed,angular,
                    (ros::WallTime::now()-compute_started_).toSec()*1000);
  std_msgs::String status;status.data="tracking";status_pub_.publish(status);return true;
}
}  // namespace warthog_campus_navigation
PLUGINLIB_EXPORT_CLASS(warthog_campus_navigation::CampusLocalPlanner, nav_core::BaseLocalPlanner)
