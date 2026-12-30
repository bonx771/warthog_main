// Adapted from velicle_outdoor/outdoorSensorInterface.cpp; see ../../THIRD_PARTY.md.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <XmlRpcValue.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace {

template <typename MessagePtr>
ros::Time messageStamp(const MessagePtr& message) {
  return message->header.stamp;
}

bool finiteQuaternion(const geometry_msgs::Quaternion& q) {
  return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) &&
         (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-12;
}

tf2::Quaternion normalizedQuaternion(const geometry_msgs::Quaternion& message) {
  tf2::Quaternion quaternion(message.x, message.y, message.z, message.w);
  quaternion.normalize();
  return quaternion;
}

const sensor_msgs::PointField* findField(
    const sensor_msgs::PointCloud2& cloud, const std::string& name) {
  const auto field = std::find_if(
      cloud.fields.begin(), cloud.fields.end(),
      [&name](const sensor_msgs::PointField& candidate) {
        return candidate.name == name;
      });
  return field == cloud.fields.end() ? nullptr : &(*field);
}

template <typename Value>
Value readField(const uint8_t* point_data,
                const sensor_msgs::PointField& field) {
  Value value;
  std::memcpy(&value, point_data + field.offset, sizeof(Value));
  return value;
}

}  // namespace

class OutdoorSensorInterface {
 public:
  OutdoorSensorInterface()
      : private_nh_("~"),
        tf_listener_(tf_buffer_) {
    private_nh_.param<std::string>("odom_topic", odom_topic_,
                                   "/outdoor_waypoint_nav/odometry/filtered");
    private_nh_.param<std::string>("imu_topic", imu_topic_, "/imu/data_new");
    private_nh_.param<std::string>("cloud_topic", cloud_topic_,
                                   "/rslidar_points");
    private_nh_.param<std::string>("state_topic", state_topic_,
                                   "/state_estimation");
    private_nh_.param<std::string>("scan_state_topic", scan_state_topic_,
                                   "/campus_3d/state_at_scan");
    private_nh_.param<std::string>("registered_cloud_topic",
                                   registered_cloud_topic_,
                                   "/registered_scan");
    private_nh_.param<std::string>("terrain_topic", terrain_topic_,
                                   "/terrain_map");
    private_nh_.param<std::string>("terrain_input_topic",
                                   terrain_input_topic_,
                                   "/velicle_outdoor/terrain_map_raw");
    private_nh_.param<std::string>("target_frame", target_frame_, "map");
    private_nh_.param<std::string>("base_frame", base_frame_, "base_link");
    private_nh_.param<std::string>("sensor_frame", sensor_frame_, "rslidar");
    private_nh_.param<std::string>("state_child_frame", state_child_frame_,
                                   "sensor");

    private_nh_.param("self_filter_half_length", self_half_length_, 0.80);
    private_nh_.param("self_filter_half_width", self_half_width_, 0.73);
    private_nh_.param("self_filter_min_z", self_min_z_, -0.45);
    private_nh_.param("self_filter_max_z", self_max_z_, 1.50);
    loadSelfOcclusion();
    private_nh_.param("use_imu_roll_pitch", use_imu_roll_pitch_, true);
    private_nh_.param("imu_roll_sign", imu_roll_sign_, 1.0);
    private_nh_.param("imu_pitch_sign", imu_pitch_sign_, 1.0);
    private_nh_.param("imu_roll_offset", imu_roll_offset_, 0.0);
    private_nh_.param("imu_pitch_offset", imu_pitch_offset_, 0.0);
    private_nh_.param("max_odom_age", max_odom_age_, 0.15);
    private_nh_.param("max_imu_age", max_imu_age_, 0.15);
    private_nh_.param("history_duration", history_duration_, 2.0);
    private_nh_.param("tf_timeout", tf_timeout_, 0.10);
    private_nh_.param("publish_sensor_tf", publish_sensor_tf_, true);
    private_nh_.param("publish_state_on_odom", publish_state_on_odom_, true);
    private_nh_.param("enable_deskew", enable_deskew_, true);
    private_nh_.param<std::string>("point_time_field", point_time_field_,
                                   "timestamp");
    private_nh_.param("deskew_time_step", deskew_time_step_, 0.002);
    private_nh_.param("max_scan_duration", max_scan_duration_, 0.20);
    private_nh_.param("terrain_exclusion_radius", terrain_exclusion_radius_,
                      2.0);
    private_nh_.param("adjust_z_from_terrain", adjust_z_from_terrain_, true);
    private_nh_.param("base_height_above_ground", base_height_above_ground_,
                      0.30);
    private_nh_.param("terrain_radius", terrain_radius_, 0.8);
    private_nh_.param("terrain_ground_intensity_threshold",
                      terrain_ground_intensity_threshold_, 0.10);
    private_nh_.param("terrain_min_points", terrain_min_points_, 20);
    private_nh_.param("terrain_z_smoothing", terrain_z_smoothing_, 0.20);
    private_nh_.param("terrain_max_z_step", terrain_max_z_step_, 0.20);

    history_duration_ = std::max(0.5, history_duration_);
    max_odom_age_ = std::max(0.0, max_odom_age_);
    max_imu_age_ = std::max(0.0, max_imu_age_);
    tf_timeout_ = std::max(0.0, tf_timeout_);
    deskew_time_step_ = std::max(0.0005, deskew_time_step_);
    max_scan_duration_ = std::max(0.01, max_scan_duration_);
    terrain_exclusion_radius_ = std::max(0.0, terrain_exclusion_radius_);
    terrain_radius_ = std::max(0.1, terrain_radius_);
    terrain_min_points_ = std::max(1, terrain_min_points_);
    terrain_z_smoothing_ =
        std::max(0.0, std::min(1.0, terrain_z_smoothing_));
    terrain_max_z_step_ = std::max(0.01, terrain_max_z_step_);

    state_publisher_ = nh_.advertise<nav_msgs::Odometry>(state_topic_, 20);
    scan_state_publisher_ =
        nh_.advertise<nav_msgs::Odometry>(scan_state_topic_, 5);
    registered_cloud_publisher_ =
        nh_.advertise<sensor_msgs::PointCloud2>(registered_cloud_topic_, 3);
    terrain_publisher_ =
        nh_.advertise<sensor_msgs::PointCloud2>(terrain_topic_, 2);

    odom_subscriber_ = nh_.subscribe(odom_topic_, 200,
                                     &OutdoorSensorInterface::odomCallback, this,
                                     ros::TransportHints().tcpNoDelay());
    imu_subscriber_ = nh_.subscribe(imu_topic_, 400,
                                    &OutdoorSensorInterface::imuCallback, this,
                                    ros::TransportHints().tcpNoDelay());
    cloud_subscriber_ = nh_.subscribe(cloud_topic_, 5,
                                      &OutdoorSensorInterface::cloudCallback,
                                      this,
                                      ros::TransportHints().tcpNoDelay());
    terrain_subscriber_ = nh_.subscribe(
        terrain_input_topic_, 2, &OutdoorSensorInterface::terrainCallback, this,
        ros::TransportHints().tcpNoDelay());

    ROS_INFO_STREAM("Outdoor sensor interface ready: " << odom_topic_ << " + "
                    << imu_topic_ << " + " << cloud_topic_ << " -> "
                    << state_topic_ << " + " << registered_cloud_topic_
                    << " in frame " << target_frame_);
    ROS_INFO("Outdoor terrain filter: %.2f m exclusion radius; deskew %s.",
             terrain_exclusion_radius_, enable_deskew_ ? "enabled" : "disabled");
  }

 private:
  using OdomPtr = nav_msgs::OdometryConstPtr;
  using ImuPtr = sensor_msgs::ImuConstPtr;

  template <typename MessagePtr>
  MessagePtr nearestMessage(const std::deque<MessagePtr>& messages,
                            const ros::Time& stamp,
                            double maximum_age) const {
    if (messages.empty()) {
      return MessagePtr();
    }

    const auto best = std::min_element(
        messages.begin(), messages.end(),
        [&stamp](const MessagePtr& lhs, const MessagePtr& rhs) {
          return std::fabs((messageStamp(lhs) - stamp).toSec()) <
                 std::fabs((messageStamp(rhs) - stamp).toSec());
        });

    if (best == messages.end()) {
      return MessagePtr();
    }
    if (stamp.isZero() || messageStamp(*best).isZero()) {
      return *best;
    }
    if (std::fabs((messageStamp(*best) - stamp).toSec()) > maximum_age) {
      return MessagePtr();
    }
    return *best;
  }

  template <typename MessagePtr>
  void prune(std::deque<MessagePtr>& messages) {
    if (messages.empty()) {
      return;
    }
    const ros::Time newest = messageStamp(messages.back());
    while (messages.size() > 2 &&
           (newest - messageStamp(messages.front())).toSec() >
               history_duration_) {
      messages.pop_front();
    }
  }

  template <typename MessagePtr>
  bool interpolationBounds(const std::deque<MessagePtr>& messages,
                           const ros::Time& stamp,
                           double maximum_age,
                           MessagePtr& before,
                           MessagePtr& after,
                           double& fraction) const {
    if (messages.empty() || stamp.isZero()) {
      return false;
    }

    const auto upper = std::lower_bound(
        messages.begin(), messages.end(), stamp,
        [](const MessagePtr& message, const ros::Time& query_stamp) {
          return messageStamp(message) < query_stamp;
        });

    if (upper == messages.begin()) {
      if (std::fabs((messageStamp(*upper) - stamp).toSec()) > maximum_age) {
        return false;
      }
      before = *upper;
      after = *upper;
      fraction = 0.0;
      return true;
    }
    if (upper == messages.end()) {
      const MessagePtr& last = messages.back();
      if (std::fabs((messageStamp(last) - stamp).toSec()) > maximum_age) {
        return false;
      }
      before = last;
      after = last;
      fraction = 0.0;
      return true;
    }

    before = *(upper - 1);
    after = *upper;
    const double before_age = (stamp - messageStamp(before)).toSec();
    const double after_age = (messageStamp(after) - stamp).toSec();
    if (before_age > maximum_age || after_age > maximum_age) {
      return false;
    }
    const double interval = before_age + after_age;
    fraction = interval > 1e-9 ? before_age / interval : 0.0;
    return true;
  }

  bool interpolatedSensorPose(const std::deque<OdomPtr>& odometry,
                              const std::deque<ImuPtr>& imu_messages,
                              const ros::Time& stamp,
                              const tf2::Transform& target_to_odom,
                              const tf2::Transform& base_to_cloud,
                              tf2::Transform& target_to_cloud) {
    OdomPtr odom_before;
    OdomPtr odom_after;
    double odom_fraction = 0.0;
    if (!interpolationBounds(odometry, stamp, max_odom_age_, odom_before,
                             odom_after, odom_fraction) ||
        !finiteQuaternion(odom_before->pose.pose.orientation) ||
        !finiteQuaternion(odom_after->pose.pose.orientation)) {
      return false;
    }

    const auto& before_position = odom_before->pose.pose.position;
    const auto& after_position = odom_after->pose.pose.position;
    const double x = before_position.x +
                     odom_fraction * (after_position.x - before_position.x);
    const double y = before_position.y +
                     odom_fraction * (after_position.y - before_position.y);
    double z = before_position.z +
               odom_fraction * (after_position.z - before_position.z);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      return false;
    }

    const tf2::Quaternion odom_orientation =
        normalizedQuaternion(odom_before->pose.pose.orientation)
            .slerp(normalizedQuaternion(odom_after->pose.pose.orientation),
                   odom_fraction)
            .normalized();
    double odom_roll = 0.0;
    double odom_pitch = 0.0;
    double odom_yaw = 0.0;
    tf2::Matrix3x3(odom_orientation)
        .getRPY(odom_roll, odom_pitch, odom_yaw);

    double roll = odom_roll;
    double pitch = odom_pitch;
    if (use_imu_roll_pitch_) {
      ImuPtr imu_before;
      ImuPtr imu_after;
      double imu_fraction = 0.0;
      if (!interpolationBounds(imu_messages, stamp, max_imu_age_, imu_before,
                               imu_after, imu_fraction) ||
          !finiteQuaternion(imu_before->orientation) ||
          !finiteQuaternion(imu_after->orientation)) {
        return false;
      }
      const tf2::Quaternion imu_orientation =
          normalizedQuaternion(imu_before->orientation)
              .slerp(normalizedQuaternion(imu_after->orientation),
                     imu_fraction)
              .normalized();
      double imu_roll = 0.0;
      double imu_pitch = 0.0;
      double imu_yaw_unused = 0.0;
      tf2::Matrix3x3(imu_orientation)
          .getRPY(imu_roll, imu_pitch, imu_yaw_unused);
      roll = imu_roll_sign_ * imu_roll + imu_roll_offset_;
      pitch = imu_pitch_sign_ * imu_pitch + imu_pitch_offset_;
    }

    {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      if (adjust_z_from_terrain_ && have_terrain_adjusted_z_) {
        z = terrain_adjusted_z_;
      }
    }

    tf2::Quaternion base_orientation;
    base_orientation.setRPY(roll, pitch, odom_yaw);
    base_orientation.normalize();
    const tf2::Transform odom_to_base(base_orientation,
                                      tf2::Vector3(x, y, z));
    target_to_cloud = target_to_odom * odom_to_base * base_to_cloud;
    return true;
  }

  bool pointStamp(double raw_time,
                  const ros::Time& cloud_stamp,
                  ros::Time& point_stamp) const {
    if (!std::isfinite(raw_time)) {
      return false;
    }

    double seconds = raw_time;
    if (raw_time < 1.0e8) {
      if (std::fabs(raw_time) > max_scan_duration_) {
        return false;
      }
      seconds = cloud_stamp.toSec() + raw_time;
    }
    point_stamp.fromSec(seconds);
    const double offset = (point_stamp - cloud_stamp).toSec();
    return offset >= -0.005 && offset <= max_scan_duration_;
  }

  // ~self_occlusion: list of [azimuth from, azimuth to, lowest clear
  // elevation] in degrees, in the LiDAR frame.
  void loadSelfOcclusion() {
    XmlRpc::XmlRpcValue sectors;
    if (!private_nh_.getParam("self_occlusion", sectors)) {
      return;
    }
    const auto number = [](XmlRpc::XmlRpcValue& value, double& result) {
      if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        result = static_cast<int>(value);
      } else if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        result = static_cast<double>(value);
      } else {
        return false;
      }
      return std::isfinite(result);
    };

    std::vector<double> slopes(kOcclusionBins,
                               -std::numeric_limits<double>::infinity());
    double highest_slope = -std::numeric_limits<double>::infinity();
    bool valid = sectors.getType() == XmlRpc::XmlRpcValue::TypeArray;
    for (int i = 0; valid && i < sectors.size(); ++i) {
      double from = 0.0;
      double to = 0.0;
      double elevation = 0.0;
      valid = sectors[i].getType() == XmlRpc::XmlRpcValue::TypeArray &&
              sectors[i].size() == 3 && number(sectors[i][0], from) &&
              number(sectors[i][1], to) && number(sectors[i][2], elevation) &&
              from >= -180.0 && from < to && to <= 180.0 &&
              elevation > -90.0 && elevation < 0.0;
      if (!valid) {
        break;
      }
      const double slope = std::tan(elevation * M_PI / 180.0);
      highest_slope = std::max(highest_slope, slope);
      for (int bin = 0; bin < kOcclusionBins; ++bin) {
        const double azimuth = (bin + 0.5) * 360.0 / kOcclusionBins - 180.0;
        if (azimuth >= from && azimuth < to) {
          slopes[bin] = std::max(slopes[bin], slope);
        }
      }
    }
    if (!valid) {
      ROS_ERROR("Ignoring self_occlusion: every entry must be [azimuth from, "
                "azimuth to, elevation] in degrees with -180 <= from < to <= "
                "180 and -90 < elevation < 0.");
      return;
    }
    occlusion_slopes_ = slopes;
    highest_occlusion_slope_ = highest_slope;
    ROS_INFO("Self occlusion: %d sectors where the robot blocks the LiDAR.",
             sectors.size());
  }

  // True when the ray to this point (LiDAR frame) runs into the robot. What it
  // returns is a multipath echo, not an object: echoes below the ground pull
  // the terrain estimate down and turn the real ground into an obstacle.
  bool blockedByRobot(double x, double y, double z) const {
    if (occlusion_slopes_.empty()) {
      return false;
    }
    const double range = std::hypot(x, y);
    if (z >= highest_occlusion_slope_ * range) {
      return false;
    }
    const int bin = static_cast<int>((std::atan2(y, x) + M_PI) *
                                     kOcclusionBins / (2.0 * M_PI));
    return z < occlusion_slopes_[std::min(bin, kOcclusionBins - 1)] * range;
  }

  bool registerCloud(const sensor_msgs::PointCloud2& cloud,
                     const ros::Time& cloud_stamp,
                     const tf2::Transform& fallback_transform,
                     sensor_msgs::PointCloud2& registered_cloud) {
    const sensor_msgs::PointField* field_x = findField(cloud, "x");
    const sensor_msgs::PointField* field_y = findField(cloud, "y");
    const sensor_msgs::PointField* field_z = findField(cloud, "z");
    const sensor_msgs::PointField* field_intensity =
        findField(cloud, "intensity");
    const sensor_msgs::PointField* field_time =
        findField(cloud, point_time_field_);
    const auto fieldFits = [&cloud](const sensor_msgs::PointField* field,
                                    size_t value_size) {
      return field && static_cast<size_t>(field->offset) + value_size <=
                          cloud.point_step;
    };
    if (!field_x || !field_y || !field_z ||
        field_x->datatype != sensor_msgs::PointField::FLOAT32 ||
        field_y->datatype != sensor_msgs::PointField::FLOAT32 ||
        field_z->datatype != sensor_msgs::PointField::FLOAT32 ||
        !fieldFits(field_x, sizeof(float)) ||
        !fieldFits(field_y, sizeof(float)) ||
        !fieldFits(field_z, sizeof(float)) || cloud.point_step == 0 ||
        static_cast<size_t>(cloud.row_step) * cloud.height >
            cloud.data.size() ||
        cloud.is_bigendian) {
      ROS_ERROR_THROTTLE(
          2.0,
          "Cannot register LiDAR cloud: x/y/z must be little-endian FLOAT32.");
      return false;
    }

    const bool have_intensity =
        field_intensity &&
        field_intensity->datatype == sensor_msgs::PointField::FLOAT32 &&
        fieldFits(field_intensity, sizeof(float));
    bool can_deskew = enable_deskew_ && field_time &&
                      field_time->datatype == sensor_msgs::PointField::FLOAT64 &&
                      fieldFits(field_time, sizeof(double));
    if (enable_deskew_ && !can_deskew) {
      ROS_WARN_THROTTLE(
          5.0,
          "LiDAR deskew fallback: PointCloud2 has no FLOAT64 field '%s'.",
          point_time_field_.c_str());
    }

    std::deque<OdomPtr> odometry;
    std::deque<ImuPtr> imu_messages;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      odometry = odom_history_;
      imu_messages = imu_history_;
    }

    tf2::Transform target_to_odom = tf2::Transform::getIdentity();
    tf2::Transform base_to_cloud = tf2::Transform::getIdentity();
    // Extrinsics are also required for a box self-filter when deskew falls
    // back. No circular blind zone is applied to navigation obstacles.
    try {
      if (cloud.header.frame_id != base_frame_) {
        tf2::fromMsg(tf_buffer_.lookupTransform(base_frame_, cloud.header.frame_id,
                         cloud_stamp, ros::Duration(tf_timeout_)).transform, base_to_cloud);
      }
    } catch (const tf2::TransformException& error) {
      ROS_WARN_THROTTLE(2.0, "Self-filter needs sensor extrinsics: %s", error.what());
      return false;
    }
    if (can_deskew) {
      const OdomPtr reference_odom =
          nearestMessage(odometry, cloud_stamp, max_odom_age_);
      if (!reference_odom || reference_odom->header.frame_id.empty()) {
        can_deskew = false;
      } else {
        try {
          if (target_frame_ != reference_odom->header.frame_id) {
            const geometry_msgs::TransformStamped transform =
                tf_buffer_.lookupTransform(target_frame_,
                                           reference_odom->header.frame_id,
                                           cloud_stamp,
                                           ros::Duration(tf_timeout_));
            tf2::fromMsg(transform.transform, target_to_odom);
          }
          if (cloud.header.frame_id != base_frame_) {
            const geometry_msgs::TransformStamped transform =
                tf_buffer_.lookupTransform(base_frame_, cloud.header.frame_id,
                                           cloud_stamp,
                                           ros::Duration(tf_timeout_));
            tf2::fromMsg(transform.transform, base_to_cloud);
          }
        } catch (const tf2::TransformException& error) {
          ROS_WARN_THROTTLE(2.0, "LiDAR deskew fallback: %s", error.what());
          can_deskew = false;
        }
      }
    }

    pcl::PointCloud<pcl::PointXYZI> output;
    output.reserve(static_cast<size_t>(cloud.width) * cloud.height);
    std::unordered_map<int64_t, tf2::Transform> transform_cache;
    std::unordered_set<int64_t> failed_transform_bins;
    size_t deskewed_points = 0;
    size_t fallback_points = 0;

    for (uint32_t row = 0; row < cloud.height; ++row) {
      const uint8_t* row_data = cloud.data.data() + row * cloud.row_step;
      for (uint32_t column = 0; column < cloud.width; ++column) {
        const uint8_t* point_data = row_data + column * cloud.point_step;
        const float x = readField<float>(point_data, *field_x);
        const float y = readField<float>(point_data, *field_y);
        const float z = readField<float>(point_data, *field_z);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          continue;
        }

        if (blockedByRobot(x, y, z)) {
          continue;
        }
        const tf2::Vector3 body_point = base_to_cloud * tf2::Vector3(x, y, z);
        if (std::fabs(body_point.x()) <= self_half_length_ &&
            std::fabs(body_point.y()) <= self_half_width_ &&
            body_point.z() >= self_min_z_ && body_point.z() <= self_max_z_) {
          continue;
        }
        tf2::Transform point_transform = fallback_transform;
        bool point_was_deskewed = false;
        if (can_deskew) {
          ros::Time measurement_stamp;
          const double raw_time = readField<double>(point_data, *field_time);
          if (pointStamp(raw_time, cloud_stamp, measurement_stamp)) {
            const int64_t time_bin = static_cast<int64_t>(std::llround(
                (measurement_stamp - cloud_stamp).toSec() /
                deskew_time_step_));
            const auto cached = transform_cache.find(time_bin);
            if (cached != transform_cache.end()) {
              point_transform = cached->second;
              point_was_deskewed = true;
            } else if (failed_transform_bins.count(time_bin) == 0) {
              const ros::Time bin_stamp =
                  cloud_stamp + ros::Duration(time_bin * deskew_time_step_);
              tf2::Transform interpolated_transform;
              if (interpolatedSensorPose(odometry, imu_messages, bin_stamp,
                                         target_to_odom, base_to_cloud,
                                         interpolated_transform)) {
                transform_cache.emplace(time_bin, interpolated_transform);
                point_transform = interpolated_transform;
                point_was_deskewed = true;
              } else {
                failed_transform_bins.insert(time_bin);
              }
            }
          }
        }

        const tf2::Vector3 transformed =
            point_transform * tf2::Vector3(x, y, z);
        pcl::PointXYZI point;
        point.x = transformed.x();
        point.y = transformed.y();
        point.z = transformed.z();
        point.intensity =
            have_intensity ? readField<float>(point_data, *field_intensity)
                           : 0.0f;
        output.push_back(point);
        if (point_was_deskewed) {
          ++deskewed_points;
        } else {
          ++fallback_points;
        }
      }
    }

    output.width = static_cast<uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;
    pcl::toROSMsg(output, registered_cloud);
    registered_cloud.header = cloud.header;
    registered_cloud.header.stamp = cloud_stamp;
    registered_cloud.header.frame_id = target_frame_;

    if (enable_deskew_ && fallback_points > 0) {
      ROS_WARN_THROTTLE(
          5.0,
          "LiDAR deskew used the scan pose for %zu/%zu valid points; check "
          "point timestamps and odometry/IMU history.",
          fallback_points, output.size());
    }
    ROS_DEBUG_THROTTLE(2.0, "LiDAR deskewed %zu/%zu valid points.",
                       deskewed_points, output.size());
    return true;
  }

  void odomCallback(const OdomPtr& odom) {
    ImuPtr imu;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      odom_history_.push_back(odom);
      prune(odom_history_);
      imu = nearestMessage(imu_history_, odom->header.stamp, max_imu_age_);
    }

    if (!publish_state_on_odom_) {
      return;
    }
    if (use_imu_roll_pitch_ && !imu) {
      ROS_WARN_THROTTLE(2.0,
                        "Waiting for IMU close to odometry timestamp; state "
                        "publication is held.");
      return;
    }

    tf2::Transform target_to_sensor;
    if (!sensorPose(*odom, imu, odom->header.stamp, sensor_frame_,
                    target_to_sensor)) {
      return;
    }
    publishState(*odom, imu, odom->header.stamp, target_to_sensor);
  }

  void imuCallback(const ImuPtr& imu) {
    if (!finiteQuaternion(imu->orientation)) {
      ROS_WARN_THROTTLE(2.0, "Ignoring IMU message with invalid orientation.");
      return;
    }
    std::lock_guard<std::mutex> lock(history_mutex_);
    imu_history_.push_back(imu);
    prune(imu_history_);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud) {
    const ros::Time cloud_stamp =
        cloud->header.stamp.isZero() ? ros::Time::now() : cloud->header.stamp;

    OdomPtr odom;
    ImuPtr imu;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      odom = nearestMessage(odom_history_, cloud_stamp, max_odom_age_);
      imu = nearestMessage(imu_history_, cloud_stamp, max_imu_age_);
    }

    if (!odom) {
      ROS_WARN_THROTTLE(2.0,
                        "Dropping LiDAR cloud: no odometry within %.3f s.",
                        max_odom_age_);
      return;
    }
    if (use_imu_roll_pitch_ && !imu) {
      ROS_WARN_THROTTLE(2.0,
                        "Dropping LiDAR cloud: no IMU orientation within "
                        "%.3f s.",
                        max_imu_age_);
      return;
    }
    if (cloud->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(2.0, "Dropping LiDAR cloud with an empty frame_id.");
      return;
    }

    tf2::Transform target_to_cloud;
    if (!sensorPose(*odom, imu, cloud_stamp, cloud->header.frame_id,
                    target_to_cloud)) {
      return;
    }

    sensor_msgs::PointCloud2 registered_cloud;
    if (!registerCloud(*cloud, cloud_stamp, target_to_cloud, registered_cloud)) {
      return;
    }
    registered_cloud_publisher_.publish(registered_cloud);

    tf2::Transform target_to_sensor = target_to_cloud;
    if (cloud->header.frame_id != sensor_frame_) {
      if (!sensorPose(*odom, imu, cloud_stamp, sensor_frame_,
                      target_to_sensor)) {
        return;
      }
    }
    // The scan is stamped at its first point, so this pose is at least one
    // sweep old. Never mix it into the live state when odometry drives that
    // topic: the path follower would see the robot jump backward every scan.
    scan_state_publisher_.publish(
        makeState(*odom, imu, cloud_stamp, target_to_sensor));
    if (!publish_state_on_odom_) {
      publishState(*odom, imu, cloud_stamp, target_to_sensor);
    }
  }

  void terrainCallback(const sensor_msgs::PointCloud2ConstPtr& terrain) {
    double sensor_x = 0.0;
    double sensor_y = 0.0;
    {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      if (!have_latest_sensor_position_) {
        return;
      }
      sensor_x = latest_sensor_x_;
      sensor_y = latest_sensor_y_;
    }

    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*terrain, cloud);
    pcl::PointCloud<pcl::PointXYZI> filtered_cloud;
    filtered_cloud.reserve(cloud.size());
    const double exclusion_radius_squared =
        terrain_exclusion_radius_ * terrain_exclusion_radius_;
    for (const pcl::PointXYZI& point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
        continue;
      }
      const double dx = point.x - sensor_x;
      const double dy = point.y - sensor_y;
      if (dx * dx + dy * dy >= exclusion_radius_squared) {
        filtered_cloud.push_back(point);
      }
    }
    filtered_cloud.width = static_cast<uint32_t>(filtered_cloud.size());
    filtered_cloud.height = 1;
    filtered_cloud.is_dense = false;

    sensor_msgs::PointCloud2 filtered_message;
    pcl::toROSMsg(filtered_cloud, filtered_message);
    filtered_message.header = terrain->header;
    filtered_message.header.frame_id = target_frame_;
    terrain_publisher_.publish(filtered_message);

    if (!adjust_z_from_terrain_) {
      return;
    }

    std::vector<double> ground_heights;
    ground_heights.reserve(cloud.size());
    const double radius_squared = terrain_radius_ * terrain_radius_;
    for (const pcl::PointXYZI& point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
        continue;
      }
      const double dx = point.x - sensor_x;
      const double dy = point.y - sensor_y;
      if (dx * dx + dy * dy <= radius_squared &&
          point.intensity < terrain_ground_intensity_threshold_) {
        ground_heights.push_back(point.z);
      }
    }

    if (static_cast<int>(ground_heights.size()) < terrain_min_points_) {
      return;
    }
    const auto middle = ground_heights.begin() + ground_heights.size() / 2;
    std::nth_element(ground_heights.begin(), middle, ground_heights.end());
    const double desired_base_z = *middle + base_height_above_ground_;

    std::lock_guard<std::mutex> lock(terrain_mutex_);
    if (!have_terrain_adjusted_z_) {
      terrain_adjusted_z_ = desired_base_z;
      have_terrain_adjusted_z_ = true;
      ROS_INFO("Terrain-relative Z initialized at %.3f m.",
               terrain_adjusted_z_);
      return;
    }
    const double limited_error =
        std::max(-terrain_max_z_step_,
                 std::min(desired_base_z - terrain_adjusted_z_,
                          terrain_max_z_step_));
    terrain_adjusted_z_ += terrain_z_smoothing_ * limited_error;
  }

  bool sensorPose(const nav_msgs::Odometry& odom,
                  const ImuPtr& imu,
                  const ros::Time& stamp,
                  const std::string& requested_sensor_frame,
                  tf2::Transform& target_to_sensor) {
    if (!finiteQuaternion(odom.pose.pose.orientation)) {
      ROS_WARN_THROTTLE(2.0, "Odometry orientation is invalid.");
      return false;
    }

    const std::string odom_frame = odom.header.frame_id;
    if (odom_frame.empty()) {
      ROS_WARN_THROTTLE(2.0, "Odometry frame_id is empty.");
      return false;
    }
    if (!odom.child_frame_id.empty() && odom.child_frame_id != base_frame_) {
      ROS_WARN_THROTTLE(5.0,
                        "Odometry child frame is '%s', expected '%s'. Pose is "
                        "still treated as the base pose.",
                        odom.child_frame_id.c_str(), base_frame_.c_str());
    }

    double odom_roll = 0.0;
    double odom_pitch = 0.0;
    double odom_yaw = 0.0;
    tf2::Matrix3x3(normalizedQuaternion(odom.pose.pose.orientation))
        .getRPY(odom_roll, odom_pitch, odom_yaw);

    double roll = odom_roll;
    double pitch = odom_pitch;
    if (use_imu_roll_pitch_) {
      if (!imu || !finiteQuaternion(imu->orientation)) {
        return false;
      }
      double imu_roll = 0.0;
      double imu_pitch = 0.0;
      double imu_yaw_unused = 0.0;
      tf2::Matrix3x3(normalizedQuaternion(imu->orientation))
          .getRPY(imu_roll, imu_pitch, imu_yaw_unused);
      roll = imu_roll_sign_ * imu_roll + imu_roll_offset_;
      pitch = imu_pitch_sign_ * imu_pitch + imu_pitch_offset_;
    }

    tf2::Quaternion base_orientation;
    base_orientation.setRPY(roll, pitch, odom_yaw);
    base_orientation.normalize();

    const auto& position = odom.pose.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z)) {
      ROS_WARN_THROTTLE(2.0, "Odometry position is invalid.");
      return false;
    }
    double base_z = position.z;
    if (adjust_z_from_terrain_) {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      if (have_terrain_adjusted_z_) {
        base_z = terrain_adjusted_z_;
      }
    }
    const tf2::Transform odom_to_base(
        base_orientation, tf2::Vector3(position.x, position.y, base_z));

    tf2::Transform target_to_odom = tf2::Transform::getIdentity();
    tf2::Transform base_to_sensor = tf2::Transform::getIdentity();
    try {
      if (target_frame_ != odom_frame) {
        const geometry_msgs::TransformStamped transform =
            tf_buffer_.lookupTransform(target_frame_, odom_frame, stamp,
                                       ros::Duration(tf_timeout_));
        tf2::fromMsg(transform.transform, target_to_odom);
      }
      if (requested_sensor_frame != base_frame_) {
        const geometry_msgs::TransformStamped transform =
            tf_buffer_.lookupTransform(base_frame_, requested_sensor_frame,
                                       stamp, ros::Duration(tf_timeout_));
        tf2::fromMsg(transform.transform, base_to_sensor);
      }
    } catch (const tf2::TransformException& error) {
      ROS_WARN_THROTTLE(2.0, "Cannot build outdoor sensor pose: %s",
                        error.what());
      return false;
    }

    target_to_sensor = target_to_odom * odom_to_base * base_to_sensor;
    return true;
  }

  nav_msgs::Odometry makeState(const nav_msgs::Odometry& source_odom,
                               const ImuPtr& imu,
                               const ros::Time& stamp,
                               const tf2::Transform& target_to_sensor) const {
    nav_msgs::Odometry state;
    state.header.stamp = stamp;
    state.header.frame_id = target_frame_;
    state.child_frame_id = state_child_frame_;
    state.pose.pose.position.x = target_to_sensor.getOrigin().x();
    state.pose.pose.position.y = target_to_sensor.getOrigin().y();
    state.pose.pose.position.z = target_to_sensor.getOrigin().z();
    state.pose.pose.orientation = tf2::toMsg(target_to_sensor.getRotation());
    state.pose.covariance = source_odom.pose.covariance;
    state.twist = source_odom.twist;
    if (imu) {
      state.twist.twist.angular.x = imu->angular_velocity.x;
      state.twist.twist.angular.y = imu->angular_velocity.y;
    }
    return state;
  }

  void publishState(const nav_msgs::Odometry& source_odom,
                    const ImuPtr& imu,
                    const ros::Time& stamp,
                    const tf2::Transform& target_to_sensor) {
    const nav_msgs::Odometry state =
        makeState(source_odom, imu, stamp, target_to_sensor);
    state_publisher_.publish(state);

    {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      latest_sensor_x_ = target_to_sensor.getOrigin().x();
      latest_sensor_y_ = target_to_sensor.getOrigin().y();
      have_latest_sensor_position_ = true;
    }

    if (publish_sensor_tf_) {
      geometry_msgs::TransformStamped transform;
      transform.header = state.header;
      transform.child_frame_id = state_child_frame_;
      transform.transform = tf2::toMsg(target_to_sensor);
      tf_broadcaster_.sendTransform(transform);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber odom_subscriber_;
  ros::Subscriber imu_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber terrain_subscriber_;
  ros::Publisher state_publisher_;
  ros::Publisher scan_state_publisher_;
  ros::Publisher registered_cloud_publisher_;
  ros::Publisher terrain_publisher_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  std::mutex history_mutex_;
  std::deque<OdomPtr> odom_history_;
  std::deque<ImuPtr> imu_history_;

  std::mutex terrain_mutex_;
  bool have_latest_sensor_position_ = false;
  bool have_terrain_adjusted_z_ = false;
  double latest_sensor_x_ = 0.0;
  double latest_sensor_y_ = 0.0;
  double terrain_adjusted_z_ = 0.0;

  std::string odom_topic_;
  std::string imu_topic_;
  std::string cloud_topic_;
  std::string state_topic_;
  std::string scan_state_topic_;
  std::string registered_cloud_topic_;
  std::string terrain_topic_;
  std::string terrain_input_topic_;
  std::string target_frame_;
  std::string base_frame_;
  std::string sensor_frame_;
  std::string state_child_frame_;

  bool use_imu_roll_pitch_ = true;
  bool publish_sensor_tf_ = true;
  bool publish_state_on_odom_ = true;
  bool adjust_z_from_terrain_ = true;
  bool enable_deskew_ = true;
  std::string point_time_field_ = "timestamp";
  double imu_roll_sign_ = 1.0;
  double imu_pitch_sign_ = 1.0;
  double imu_roll_offset_ = 0.0;
  double imu_pitch_offset_ = 0.0;
  double max_odom_age_ = 0.15;
  double max_imu_age_ = 0.15;
  double history_duration_ = 2.0;
  double tf_timeout_ = 0.10;
  double deskew_time_step_ = 0.002;
  double max_scan_duration_ = 0.20;
  double self_half_length_ = 0.80;
  double self_half_width_ = 0.73;
  double self_min_z_ = -0.45;
  double self_max_z_ = 1.50;
  static constexpr int kOcclusionBins = 720;
  std::vector<double> occlusion_slopes_;
  double highest_occlusion_slope_ = 0.0;
  double terrain_exclusion_radius_ = 0.0;
  double base_height_above_ground_ = 0.30;
  double terrain_radius_ = 0.8;
  double terrain_ground_intensity_threshold_ = 0.10;
  int terrain_min_points_ = 20;
  double terrain_z_smoothing_ = 0.20;
  double terrain_max_z_step_ = 0.20;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "outdoorSensorInterface");
  OutdoorSensorInterface interface;
  ros::AsyncSpinner spinner(3);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}

