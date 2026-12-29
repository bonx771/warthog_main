#pragma once
#include <warthog_campus_navigation/campus_core.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>

namespace warthog_campus_navigation {
inline Config readConfig(ros::NodeHandle& nh) {
  Config c;
  nh.param("terrain_resolution",c.resolution,c.resolution);
  nh.param("terrain_range",c.range,c.range);
  nh.param("vehicle_length",c.length,c.length); nh.param("vehicle_width",c.width,c.width);
  nh.param("footprint_padding",c.padding,c.padding);
  nh.param("obstacle_height",c.obstacle_height,c.obstacle_height);
  nh.param("ground_height",c.ground_height,c.ground_height);
  double slope=25,cross=20; nh.param("max_slope_deg",slope,slope); nh.param("max_cross_slope_deg",cross,cross);
  c.max_slope=slope*kPi/180; c.max_cross_slope=cross*kPi/180;
  nh.param("max_roughness",c.max_roughness,c.max_roughness);
  nh.param("max_step",c.max_step,c.max_step); nh.param("ground_fit_radius",c.fit_radius,c.fit_radius);
  nh.param("require_observed_ground",c.require_ground,c.require_ground);
  nh.param("ground_check_start",c.ground_check_start,c.ground_check_start);
  return c;
}
inline bool fresh(const ros::Time& stamp,double timeout,const ros::Time& now=ros::Time::now()) {
  const double age=(now-stamp).toSec();
  return !stamp.isZero() && age>=-0.05 && age<=timeout;
}
inline std::vector<Point> cloudPoints(const sensor_msgs::PointCloud2& msg,tf2_ros::Buffer& tf,
                                    const std::string& target) {
  if(msg.header.frame_id.empty()) throw std::runtime_error("Terrain cloud has no frame");
  if(msg.point_step==0 || static_cast<uint64_t>(msg.row_step)<static_cast<uint64_t>(msg.width)*msg.point_step ||
     static_cast<uint64_t>(msg.row_step)*msg.height>msg.data.size())
    throw std::runtime_error("Malformed terrain cloud layout");
  for(const std::string field: {"x","y","z","intensity"}) {
    auto f=std::find_if(msg.fields.begin(),msg.fields.end(),[&](const sensor_msgs::PointField& v){return v.name==field;});
    if(f==msg.fields.end() || f->datatype!=sensor_msgs::PointField::FLOAT32 ||
       static_cast<uint64_t>(f->offset)+sizeof(float)>msg.point_step)
      throw std::runtime_error("Terrain cloud lacks valid FLOAT32 field "+field);
  }
  tf2::Transform transform=tf2::Transform::getIdentity();
  if(target!=msg.header.frame_id) tf2::fromMsg(tf.lookupTransform(target,msg.header.frame_id,msg.header.stamp,
                                                                  ros::Duration(0.05)).transform,transform);
  pcl::PointCloud<pcl::PointXYZI> cloud; pcl::fromROSMsg(msg,cloud);
  std::vector<Point> output; output.reserve(cloud.size());
  for(const auto& p:cloud) if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&std::isfinite(p.intensity)) {
    auto q=transform*tf2::Vector3(p.x,p.y,p.z);
    output.push_back({q.x(),q.y(),q.z(),p.intensity});
  }
  return output;
}
}  // namespace warthog_campus_navigation
