// Finds moving obstacles in the registered scan (odom) up to `range` metres from
// the LiDAR and publishes position, velocity and radius of each one. Used by
// localPlanner to slow down and to pass them; it publishes no command and no costmap.
#include <geometry_msgs/Point.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <visualization_msgs/Marker.h>

#include <cmath>
#include <deque>
#include <vector>

#include <warthog_campus_navigation/system_planner/moving_obstacles.h>

class MovingObstacleNode {
 public:
  MovingObstacleNode() : private_nh_("~") {
    private_nh_.param("range", tracker_.range, tracker_.range);
    private_nh_.param("min_speed", tracker_.min_speed, tracker_.min_speed);
    private_nh_.param("max_size", tracker_.max_size, tracker_.max_size);
    private_nh_.param("confirm_time", tracker_.confirm_time, tracker_.confirm_time);
    if (!(tracker_.range > 1) || !(tracker_.range <= 40) || !(tracker_.min_speed > 0) ||
        !(tracker_.max_size > 0) || !(tracker_.confirm_time > 0 && tracker_.confirm_time < tracker_.window)) {
      ROS_FATAL("Invalid moving obstacle parameters.");
      ros::shutdown();
      return;
    }
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/moving_obstacles", 2);
    points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/moving_obstacle_points", 2);
    marker_pub_ = nh_.advertise<visualization_msgs::Marker>("/moving_obstacle_markers", 2);
    state_sub_ = nh_.subscribe("/state_estimation", 50, &MovingObstacleNode::stateCallback, this);
    scan_sub_ = nh_.subscribe("/registered_scan", 1, &MovingObstacleNode::scanCallback, this,
                              ros::TransportHints().tcpNoDelay());
    ROS_INFO("Moving obstacles: %.1f m around the LiDAR, faster than %.2f m/s.", tracker_.range, tracker_.min_speed);
  }

 private:
  void stateCallback(const nav_msgs::OdometryConstPtr& m) {
    if (!states_.empty() && m->header.stamp < states_.back()->header.stamp) states_.clear();
    states_.push_back(m);
    while (states_.size() > 100) states_.pop_front();
  }
  void scanCallback(const sensor_msgs::PointCloud2ConstPtr& m) {
    nav_msgs::OdometryConstPtr state;
    double best = 0.2;
    for (const auto& s : states_) {
      const double age = std::fabs((s->header.stamp - m->header.stamp).toSec());
      if (age < best) { best = age; state = s; }
    }
    if (!state) {
      ROS_WARN_THROTTLE(5.0, "Moving obstacles: no robot pose within 0.2 s of the scan.");
      return;
    }
    const ros::WallTime begin = ros::WallTime::now();
    const auto& p = state->pose.pose.position;
    const double reach = tracker_.range + 1.0;
    points_.clear();
    sensor_msgs::PointCloud2ConstIterator<float> x(*m, "x"), y(*m, "y"), z(*m, "z");
    for (; x != x.end(); ++x, ++y, ++z)   // comparisons are false for NaN
      if (std::fabs(*x - p.x) < reach && std::fabs(*y - p.y) < reach && std::isfinite(*z)) points_.push_back({*x, *y, *z});
    tracker_.update(points_, p.x, p.y, p.z, m->header.stamp.toSec());
    const auto moving = tracker_.moving();
    publish(moving, m->header, p.z);
    if (points_pub_.getNumSubscribers() > 0) publishPoints(m->header, p.x, p.y, p.z);
    const double ms = (ros::WallTime::now() - begin).toSec()*1000;
    sum_ += ms; max_ = std::max(max_, ms); ++count_;
    if ((begin - report_).toSec() > 10.0) {
      ROS_INFO("Moving obstacles: %zu now, %zu things tracked, compute mean %.1f max %.1f ms.", moving.size(),
               tracker_.tracks(), sum_/count_, max_);
      report_ = begin; sum_ = max_ = 0; count_ = 0;
    }
  }
  // Every scan, also without any: an empty message says that nothing moves.
  void publish(const std::vector<local_planner::MovingObstacle>& moving, const std_msgs::Header& header, double lidar_z) {
    sensor_msgs::PointCloud2 cloud;
    cloud.header = header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    const auto F = sensor_msgs::PointField::FLOAT32;
    modifier.setPointCloud2Fields(7, "x", 1, F, "y", 1, F, "z", 1, F, "vx", 1, F, "vy", 1, F, "radius", 1, F, "id", 1, F);
    modifier.resize(moving.size());
    if (!moving.empty()) {
      float* out = reinterpret_cast<float*>(cloud.data.data());
      for (const auto& o : moving) {
        const double values[7] = {o.x, o.y, lidar_z, o.vx, o.vy, o.radius, double(o.id % 1000000)};
        for (double v : values) *out++ = static_cast<float>(v);
      }
    }
    pub_.publish(cloud);

    if (marker_pub_.getNumSubscribers() == 0) return;
    visualization_msgs::Marker lines;   // outline and the way of the next 2 s
    lines.header = header; lines.ns = "moving"; lines.type = visualization_msgs::Marker::LINE_LIST;
    lines.pose.orientation.w = 1; lines.scale.x = 0.06; lines.lifetime = ros::Duration(0.5);
    lines.color.r = 1.0; lines.color.g = 0.5; lines.color.a = 1.0;
    lines.action = moving.empty() ? visualization_msgs::Marker::DELETE : visualization_msgs::Marker::ADD;
    const auto point = [&](double px, double py) {
      geometry_msgs::Point q; q.x = px; q.y = py; q.z = lidar_z - 0.5; lines.points.push_back(q);
    };
    for (const auto& o : moving) {
      for (int i = 0; i < 12; ++i) for (int k : {i, i + 1})
        point(o.x + o.radius*std::cos(k*M_PI/6), o.y + o.radius*std::sin(k*M_PI/6));
      point(o.x, o.y); point(o.x + 2*o.vx, o.y + 2*o.vy);
    }
    marker_pub_.publish(lines);
  }

  // What the tracker looked at, for the recorder: a drive can be run again with
  // other settings. The first point is the LiDAR position.
  void publishPoints(const std_msgs::Header& header, double sx, double sy, double sz) {
    const auto kept = tracker_.uprightPoints(points_, sx, sy, sz);
    sensor_msgs::PointCloud2 cloud;
    cloud.header = header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    const auto F = sensor_msgs::PointField::FLOAT32;   // without the usual padding
    modifier.setPointCloud2Fields(3, "x", 1, F, "y", 1, F, "z", 1, F);
    modifier.resize(kept.size() + 1);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    *x = sx; *y = sy; *z = sz;
    for (const auto& p : kept) { ++x; ++y; ++z; *x = p.x; *y = p.y; *z = p.z; }
    points_pub_.publish(cloud);
  }

  ros::NodeHandle nh_, private_nh_;
  local_planner::MovingObstacleTracker tracker_;
  std::vector<local_planner::ScanPoint> points_;
  std::deque<nav_msgs::OdometryConstPtr> states_;
  ros::Publisher pub_, points_pub_, marker_pub_;
  ros::Subscriber state_sub_, scan_sub_;
  ros::WallTime report_ = ros::WallTime::now();
  double sum_ = 0, max_ = 0;
  int count_ = 0;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "moving_obstacle_tracker");
  MovingObstacleNode node;
  ros::spin();
  return 0;
}
