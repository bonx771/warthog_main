#pragma once
// Short range obstacle memory. The body hides low obstacles close to the robot
// from the LiDAR (0.2 m high: up to about 2.3 m away on the Warthog diagonal),
// so an obstacle that disappears there must not be read as free space.
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <utility>
#include <unordered_map>
#include <vector>

#include <warthog_campus_navigation/system_planner/footprint_collision.h>

namespace local_planner {
struct ObstaclePoint { float x, y, h; };  // map frame, h = height above ground

// What the LiDAR can see around the body. Boxes are the Warthog URDF collision
// extents in base_link: two wheel/fender units and the chassis with diff link.
struct SensorView {
  double x = 0, y = 0, z = 0.93;       // LiDAR in base_link
  double base_height = 0.30;           // base_link above ground
  double min_range = 1.2;              // driver min_distance
  double min_elevation = -55*M_PI/180; // Helios 32
  double max_elevation = 15*M_PI/180;
  struct Box { double x0, x1, y0, y1, z0, z1; };
  std::vector<Box> body{{-0.76, 0.76, 0.408, 0.695, -0.30, 0.557},
                        {-0.76, 0.76, -0.695, -0.408, -0.30, 0.557},
                        {-0.714, 0.70, -0.408, 0.408, -0.10, 0.37}};
  // bx, by in base_link; h above ground.
  bool visible(double bx, double by, double h) const {
    const double pz = h - base_height;
    const double dx = bx - x, dy = by - y, dz = pz - z;
    const double flat = std::hypot(dx, dy), range = std::hypot(flat, dz);
    if (range < min_range) return false;
    const double elevation = std::atan2(dz, flat);
    if (elevation < min_elevation || elevation > max_elevation) return false;
    for (const auto& b : body) {
      double t0 = 0, t1 = 1;
      if (clip(x, dx, b.x0, b.x1, &t0, &t1) && clip(y, dy, b.y0, b.y1, &t0, &t1) &&
          clip(z, dz, b.z0, b.z1, &t0, &t1)) return false;
    }
    return true;
  }
 private:
  static bool clip(double o, double d, double lo, double hi, double* t0, double* t1) {
    if (std::fabs(d) < 1e-9) return o >= lo && o <= hi;
    double a = (lo - o)/d, b = (hi - o)/d;
    if (a > b) std::swap(a, b);
    *t0 = std::max(*t0, a); *t1 = std::min(*t1, b);
    return *t0 <= *t1;
  }
};

// Removes stray returns: points with fewer than min_points (itself included)
// in the 3x3 block of 0.15 m cells around them.
inline void dropSparse(std::vector<Point2>& points, int min_points) {
  if (min_points <= 1) return;
  const auto key = [](int64_t x, int64_t y) { return (x << 32) ^ (y & 0xffffffffLL); };
  const auto cell = [](float v) { return static_cast<int64_t>(std::floor(v/0.15f)); };
  std::unordered_map<int64_t, int> count;
  for (const auto& p : points) ++count[key(cell(p.x), cell(p.y))];
  points.erase(std::remove_if(points.begin(), points.end(), [&](const Point2& p) {
    int n = 0;
    for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) {
      const auto it = count.find(key(cell(p.x) + i, cell(p.y) + j));
      if (it != count.end()) n += it->second;
    }
    return n < min_points;
  }), points.end());
}

class ObstacleMemory {
 public:
  double range = 3.0;        // m around the robot
  double clear_time = 2.0;   // s visible without a return before forgetting
  double tall_clear_time = 0.4;
  double tall_height = 0.5;  // m, tall things are hit by every sweep
  // Only things that stood still are remembered, and not forever: people walk
  // away through the area the LiDAR cannot see and must not leave a ghost.
  double min_dwell = 1.0;    // s seen at the same place (0.2 m)
  // Counted while the robot stands: a stale mark must not hold it for long.
  // While it drives past, the object stays hidden for longer than that (1.5 m
  // body at 0.5 m/s) and must not be forgotten halfway.
  double max_hidden = 4.0;   // s without a return, robot standing
  double max_hidden_moving = 20.0;  // s without a return, in any case
  Footprint body = Footprint::centered(1.52, 1.38, 0);
  SensorView view;

  void clear() { cells_.clear(); places_.clear(); have_pose_ = false; moved_ = -1e9; }
  size_t size() const { return cells_.size(); }
  // cx, cy, yaw: base_link in the map frame.
  void update(const std::vector<ObstaclePoint>& seen, double cx, double cy, double yaw,
              double now) {
    if (now < last_ || now - last_ > 5.0) { if (now < last_) clear(); last_ = now; }
    const double dt = now - last_;
    last_ = now;
    ++frame_;
    if (!have_pose_ || std::hypot(cx - pose_x_, cy - pose_y_) > 0.15 ||
        std::fabs(std::remainder(yaw - pose_yaw_, 2*M_PI)) > 0.2) {
      if (have_pose_) moved_ = now;
      pose_x_ = cx; pose_y_ = cy; pose_yaw_ = yaw; have_pose_ = true;
    }
    const bool standing = now - moved_ > 1.0;
    nearest_.assign(360, 1e9f);
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (const auto& p : seen) {
      const double dx = p.x - cx, dy = p.y - cy, d = std::hypot(dx, dy);
      if (d > range + 1.0) continue;
      float& n = nearest_[bin(std::atan2(dy, dx))];
      n = std::min(n, static_cast<float>(d));
      Place& place = places_[key(p.x/4, p.y/4)];
      if (place.last < 0 || now - place.last > 1.0) place.first = now;
      place.last = now;
      Cell& cell = cells_[key(p.x, p.y)];
      cell.still = cell.still || now - place.first >= min_dwell;
      if (cell.frame != frame_) { cell.frame = frame_; ++cell.hits; cell.unseen = 0; cell.waited = 0; cell.followed = false; }
      cell.x = p.x; cell.y = p.y; cell.h = std::max(cell.h, p.h); cell.time = now;
    }
    for (auto it = cells_.begin(); it != cells_.end();) {
      Cell& e = it->second;
      const double dx = e.x - cx, dy = e.y - cy, d = std::hypot(dx, dy);
      // The robot stands there, so there is no obstacle.
      bool drop = d > range + 1.0 || pointInFootprint(
          {static_cast<float>(c*dx + s*dy), static_cast<float>(-s*dx + c*dy)},
          makeSample({0, 0, 0}), body, 0);
      if (!drop && e.frame != frame_) {
        // Noise or moving. Someone who stepped into the area the LiDAR cannot
        // see is still there, unless the same object is seen next to it.
        if (e.hits < 2 || (!e.still && now - e.time > 0.5 && (e.followed ||
            (e.followed = seenNear(seen, e.x, e.y, 0.8)) ||
            view.visible(c*dx + s*dy, -s*dx + c*dy, e.h)))) drop = now - e.time > 0.5;
        else {
          bool visible = view.visible(c*dx + s*dy, -s*dx + c*dy, e.h);
          const int b = bin(std::atan2(dy, dx));  // hidden behind a nearer obstacle?
          for (int k = -1; visible && k <= 1; ++k)
            if (nearest_[(b + k + 360) % 360] < d - 0.25) visible = false;
          if (visible) e.unseen += dt;
          if (standing) e.waited += dt;
          drop = e.unseen > (e.h >= tall_height ? tall_clear_time : clear_time) ||
                 e.waited > max_hidden || now - e.time > max_hidden_moving;
        }
      }
      if (drop) it = cells_.erase(it); else ++it;
    }
    for (auto it = places_.begin(); it != places_.end();)
      if (now - it->second.last > 1.0) it = places_.erase(it); else ++it;
  }
  // Remembered obstacles that the current terrain map does not contain.
  template <typename F> void hidden(double cx, double cy, F f) const {
    for (const auto& e : cells_)
      if (e.second.hits >= 2 && e.second.frame != frame_ &&
          std::hypot(e.second.x - cx, e.second.y - cy) <= range)
        f(e.second.x, e.second.y, e.second.h);
  }
 private:
  static bool seenNear(const std::vector<ObstaclePoint>& seen, float x, float y, float r) {
    for (const auto& p : seen) if (std::hypot(p.x - x, p.y - y) < r) return true;
    return false;
  }
  struct Cell { float x = 0, y = 0, h = 0; double time = 0, unseen = 0, waited = 0; int hits = 0; long frame = -1; bool still = false, followed = false; };
  struct Place { double first = 0, last = -1; };
  static int64_t key(double x, double y) {
    return (static_cast<int64_t>(std::floor(x/0.05)) << 32) ^
           (static_cast<int64_t>(std::floor(y/0.05)) & 0xffffffffLL);
  }
  static int bin(double a) { return (static_cast<int>(std::floor(a*180/M_PI)) + 360) % 360; }
  std::unordered_map<int64_t, Cell> cells_;
  std::unordered_map<int64_t, Place> places_;
  std::vector<float> nearest_;
  double last_ = 0, pose_x_ = 0, pose_y_ = 0, pose_yaw_ = 0, moved_ = -1e9;
  bool have_pose_ = false;
  long frame_ = 0;
};
}  // namespace local_planner
