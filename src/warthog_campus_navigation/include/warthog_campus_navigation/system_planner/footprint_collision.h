#pragma once
// Footprint based collision checking for the CMU path library.
//
// All coordinates are metres in the planner "vehicle" frame (x forward, yaw
// only, origin at the control centre at planning time). The footprint is a
// physical constant: pathScale changes the poses, never the rectangle.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace local_planner {

struct Point2 { float x, y; };
struct Pose2 { double x, y, yaw; };

inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Distances from the control centre to the four sides of the real body.
struct Footprint {
  double front, rear, left, right;
  double margin;
  static Footprint centered(double length, double width, double margin) {
    return {length/2, length/2, width/2, width/2, margin};
  }
  double circumscribed(double extra) const {
    return std::hypot(std::max(front, rear) + extra, std::max(left, right) + extra);
  }
  double inscribed() const {
    return std::min(std::min(front, rear), std::min(left, right));
  }
};

// A pose with the padding that covers the motion to its neighbouring samples.
struct Sample {
  double x, y, yaw, c, s;
  double pad_x, pad_y;  // extra half extents, metres
  double r;             // distance from the start of the path
};
inline Sample makeSample(const Pose2& p, double pad_x = 0, double pad_y = 0) {
  return {p.x, p.y, p.yaw, std::cos(p.yaw), std::sin(p.yaw), pad_x, pad_y,
          std::hypot(p.x, p.y)};
}

// Between two samples a distance ds and a heading change dyaw apart, every
// intermediate pose is within ds/2 and dyaw/2 of one of them. In the frame of
// that sample a body point (px, py) then moves at most
//   ds/2 + |py|*dyaw/2 + |px|*dyaw^2/8        along x
//   ds/2*sin(slip) + |px|*dyaw/2 + |py|*dyaw^2/8   along y
// where slip is the angle between motion and heading.
inline void sweepPadding(const Sample& a, const Sample& b, const Footprint& f,
                         double* pad_x, double* pad_y) {
  const double dx = b.x - a.x, dy = b.y - a.y, ds = std::hypot(dx, dy);
  const double dyaw = std::fabs(wrapAngle(b.yaw - a.yaw));
  const double hx = std::max(f.front, f.rear) + f.margin;
  const double hy = std::max(f.left, f.right) + f.margin;
  const double lateral = std::max(std::fabs(-a.s*dx + a.c*dy),
                                  std::fabs(-b.s*dx + b.c*dy));
  *pad_x = ds/2 + hy*dyaw/2 + hx*dyaw*dyaw/8;
  *pad_y = lateral/2 + hx*dyaw/2 + hy*dyaw*dyaw/8 + ds*dyaw/4;
}
inline void addSweepPadding(std::vector<Sample>& samples, const Footprint& f) {
  for (size_t i = 0; i + 1 < samples.size(); ++i) {
    double px, py;
    sweepPadding(samples[i], samples[i+1], f, &px, &py);
    samples[i].pad_x = std::max(samples[i].pad_x, px);
    samples[i].pad_y = std::max(samples[i].pad_y, py);
    samples[i+1].pad_x = std::max(samples[i+1].pad_x, px);
    samples[i+1].pad_y = std::max(samples[i+1].pad_y, py);
  }
}

// Reference test: one obstacle point against one pose. Boundary counts as hit.
inline bool pointInFootprint(const Point2& o, const Sample& p, const Footprint& f,
                             double margin) {
  const double dx = o.x - p.x, dy = o.y - p.y;
  const double lx = p.c*dx + p.s*dy, ly = -p.s*dx + p.c*dy;
  const double mx = margin + p.pad_x + 1e-6, my = margin + p.pad_y + 1e-6;
  return lx <= f.front + mx && lx >= -f.rear - mx &&
         ly <= f.left + my && ly >= -f.right - my;
}
// Distance from the real body (no margin) to a point; 0 inside.
inline double pointClearance(const Point2& o, const Sample& p, const Footprint& f) {
  const double dx = o.x - p.x, dy = o.y - p.y;
  const double lx = p.c*dx + p.s*dy, ly = -p.s*dx + p.c*dy;
  const double ex = std::max(0.0, std::max(lx - f.front, -f.rear - lx));
  const double ey = std::max(0.0, std::max(ly - f.left, -f.right - ly));
  return std::hypot(ex, ey);
}
// Brute force over every point: used to confirm the path that is published.
inline int firstCollisionExact(const std::vector<Point2>& obstacles,
                               const std::vector<Sample>& samples,
                               const Footprint& f, double margin) {
  for (size_t i = 0; i < samples.size(); ++i)
    for (const auto& o : obstacles)
      if (pointInFootprint(o, samples[i], f, margin)) return static_cast<int>(i);
  return -1;
}
inline double clearanceExact(const std::vector<Point2>& obstacles,
                             const std::vector<Sample>& samples, const Footprint& f) {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& p : samples)
    for (const auto& o : obstacles) best = std::min(best, pointClearance(o, p, f));
  return best;
}

// Obstacles with a Euclidean distance transform (broad phase) and buckets
// (narrow phase). Decisions of collides() are identical to the brute force test.
class ObstacleField {
 public:
  void build(const std::vector<Point2>& points, double half_size,
             double resolution = 0.05) {
    res_ = resolution;
    half_ = half_size;
    n_ = 2*static_cast<int>(std::ceil(half_/res_)) + 1;
    dist_.assign(n_*n_, 1e12f);
    points_.clear();
    bn_ = static_cast<int>(std::ceil(2*n_*res_/2/kBucket)) + 1;
    for (const auto& p : points) {
      const int x = cell(p.x), y = cell(p.y);
      if (x < 0 || y < 0 || x >= n_ || y >= n_) continue;
      dist_[y*n_ + x] = 0;
      points_.push_back(p);
    }
    empty_ = points_.empty();
    if (empty_) return;
    transform();
    // counting sort of the points into buckets
    start_.assign(bn_*bn_ + 1, 0);
    std::vector<int> id(points_.size());
    for (size_t i = 0; i < points_.size(); ++i) {
      id[i] = bucket(points_[i].y)*bn_ + bucket(points_[i].x);
      ++start_[id[i] + 1];
    }
    for (int i = 0; i < bn_*bn_; ++i) start_[i+1] += start_[i];
    std::vector<int> next(start_.begin(), start_.end() - 1);
    std::vector<Point2> sorted(points_.size());
    for (size_t i = 0; i < points_.size(); ++i) sorted[next[id[i]]++] = points_[i];
    points_.swap(sorted);
  }
  bool empty() const { return empty_; }
  const std::vector<Point2>& points() const { return points_; }

  // Lower bound of the distance from (x, y) to the nearest obstacle.
  double distance(double x, double y) const {
    if (empty_) return 1e6;
    const int ix = std::min(n_-1, std::max(0, cell(x)));
    const int iy = std::min(n_-1, std::max(0, cell(y)));
    return std::max(0.0, static_cast<double>(dist_[iy*n_ + ix]) - 1.4143*res_);
  }
  bool collides(const Sample& p, const Footprint& f, double margin,
                double center_distance) const {
    if (empty_) return false;
    const double ex = margin + p.pad_x, ey = margin + p.pad_y;
    const double e = std::max(ex, ey);
    if (center_distance > f.circumscribed(e) + 1e-4) return false;
    if (center_distance + 2.8286*res_ < f.inscribed() + margin) return true;
    // Cover the rectangle with 5 x 5 discs: free if no disc is touched, hit if
    // an obstacle is certainly inside the inscribed circle of a tile.
    const double x0 = -f.rear - ex, y0 = -f.right - ey;
    const double tx = (f.front + ex - x0)/5, ty = (f.left + ey - y0)/5;
    const double outer = std::hypot(tx, ty)/2 + 1e-4, inner = std::min(tx, ty)/2;
    bool free = true;
    for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) {
      const double lx = x0 + (i+0.5)*tx, ly = y0 + (j+0.5)*ty;
      const double d = distance(p.x + p.c*lx - p.s*ly, p.y + p.s*lx + p.c*ly);
      if (d + 2.8286*res_ < inner) return true;
      if (d <= outer) free = false;
    }
    if (free) return false;
    const double r = f.circumscribed(e);
    const int bx0 = bucket(p.x-r), bx1 = bucket(p.x+r), by0 = bucket(p.y-r), by1 = bucket(p.y+r);
    for (int by = by0; by <= by1; ++by)
      for (int k = start_[by*bn_+bx0]; k < start_[by*bn_+bx1+1]; ++k)
        if (pointInFootprint(points_[k], p, f, margin)) return true;
    return false;
  }
  // Index of the first colliding sample with r <= max_r, or -1.
  int firstCollision(const std::vector<Sample>& s, size_t begin, size_t end,
                     const Footprint& f, double margin) const {
    if (empty_) return -1;
    for (size_t i = begin; i < end;) {
      const double d = distance(s[i].x, s[i].y);
      if (collides(s[i], f, margin, d)) return static_cast<int>(i);
      // Free space: samples closer than this travel cannot reach an obstacle.
      const double slack = d - f.circumscribed(margin + 0.08);
      size_t next = i + 1;
      while (next < end && slack > 0 && s[next].pad_x < 0.08 && s[next].pad_y < 0.08 &&
             std::hypot(s[next].x - s[i].x, s[next].y - s[i].y) < slack) ++next;
      i = next;
    }
    return -1;
  }
  // Clearance of the real body, up to cap. Boundary is sampled every ~0.2 m,
  // so this is for the soft cost only.
  double clearance(const Sample& p, const Footprint& f, double cap) const {
    if (empty_ || distance(p.x, p.y) > f.circumscribed(0) + cap) return cap;
    double best = cap;
    const int nx = 7, ny = 7;
    for (int i = 0; i <= nx && best > 0; ++i) {
      const double lx = -f.rear + (f.front + f.rear)*i/nx;
      for (double ly : {-f.right, f.left}) best = std::min(best, at(p, lx, ly));
    }
    for (int j = 1; j < ny && best > 0; ++j) {
      const double ly = -f.right + (f.left + f.right)*j/ny;
      for (double lx : {-f.rear, f.front}) best = std::min(best, at(p, lx, ly));
    }
    return best;
  }

 private:
  static constexpr double kBucket = 0.25;
  double at(const Sample& p, double lx, double ly) const {
    // centre estimate: distance() is a lower bound, undo most of its bias
    return distance(p.x + p.c*lx - p.s*ly, p.y + p.s*lx + p.c*ly) + 0.7*res_;
  }
  int cell(double v) const { return static_cast<int>(std::floor(v/res_ + 0.5)) + n_/2; }
  int bucket(double v) const {
    const int b = static_cast<int>(std::floor((v + (n_/2 + 0.5)*res_)/kBucket));
    return std::min(bn_-1, std::max(0, b));
  }
  void transform() {  // Felzenszwalb & Huttenlocher, squared cells -> metres
    std::vector<float> f(n_), d(n_), z(n_+1);
    std::vector<int> v(n_);
    const auto pass = [&](int offset, int stride) {
      for (int i = 0; i < n_; ++i) f[i] = dist_[offset + i*stride];
      int k = 0;
      v[0] = 0; z[0] = -1e20f; z[1] = 1e20f;
      for (int q = 1; q < n_; ++q) {
        float s;
        while (true) {
          const int p = v[k];
          s = ((f[q] - f[p]) + static_cast<float>(q*q - p*p))/(2.0f*(q-p));
          if (s > z[k] || k == 0) break;
          --k;
        }
        if (s <= z[k]) { v[k] = q; z[k+1] = 1e20f; }
        else { ++k; v[k] = q; z[k] = s; z[k+1] = 1e20f; }
      }
      k = 0;
      for (int q = 0; q < n_; ++q) {
        while (z[k+1] < q) ++k;
        d[q] = static_cast<float>((q-v[k])*(q-v[k])) + f[v[k]];
      }
      for (int i = 0; i < n_; ++i) dist_[offset + i*stride] = d[i];
    };
    for (int x = 0; x < n_; ++x) pass(x, n_);
    for (int y = 0; y < n_; ++y) pass(y*n_, 1);
    for (auto& e : dist_) e = std::sqrt(e)*static_cast<float>(res_);
  }
  double res_ = 0.05, half_ = 0;
  int n_ = 1, bn_ = 1;
  bool empty_ = true;
  std::vector<float> dist_;
  std::vector<int> start_;
  std::vector<Point2> points_;
};

// How far the robot can turn on the spot in each direction before the safety
// footprint touches an obstacle. Angles in radians, both non negative; -1 if
// the current pose is already in collision.
struct RotationRange {
  double ccw = kFull, cw = kFull;
  static constexpr double kFull = 3.15;
  bool allows(double yaw) const { return yaw >= 0 ? yaw <= ccw : -yaw <= cw; }
};
inline RotationRange rotationRange(const ObstacleField& field, const Footprint& f,
                                   double margin, double step_length) {
  RotationRange out;
  if (field.empty()) return out;
  const double d = field.distance(0, 0);
  const double step = std::min(0.05, step_length/f.circumscribed(margin));
  for (int side = 0; side < 2; ++side) {
    double& limit = side ? out.cw : out.ccw;
    limit = -1;
    for (int i = 0; i*step <= RotationRange::kFull + step; ++i) {
      Sample a = makeSample({0, 0, (side ? -1 : 1)*i*step});
      const Sample b = makeSample({0, 0, (side ? -1 : 1)*(i+1)*step});
      if (i > 0) sweepPadding(a, b, f, &a.pad_x, &a.pad_y);
      if (field.collides(a, f, margin, d)) break;
      limit = i*step;
    }
  }
  return out;
}

// Heading change made before driving a path whose first motion points at
// `direction`: forwards within +-90 deg, otherwise reverse when allowed.
inline bool drivesReverse(double direction, bool two_way) {
  return two_way && std::fabs(wrapAngle(direction)) > M_PI/2 + 1e-6;
}
inline double headingFor(double direction, bool reverse) {
  return wrapAngle(direction + (reverse ? M_PI : 0));
}

// Path library resampled for one (scale, step). Poses are at rotation 0.
class TrajectoryLibrary {
 public:
  struct Set {
    std::vector<std::vector<Sample>> paths;  // full trajectories
    std::vector<size_t> start_size;          // samples inside the common start
  };
  // points[path] in library units, spacing about 0.01; start_length likewise.
  void load(std::vector<std::vector<Point2>> points, double start_length) {
    points_ = std::move(points); start_length_ = start_length; cache_.clear();
  }
  bool loaded() const { return !points_.empty(); }
  const std::vector<Point2>& raw(int id) const { return points_[id]; }
  const Set& get(double scale, double step, const Footprint& f) {
    const long key = std::lround(scale*1000);
    auto it = cache_.find(key);
    if (it != cache_.end()) return it->second;
    if (cache_.size() > 8) cache_.clear();
    Set& set = cache_[key];
    for (const auto& path : points_) {
      std::vector<Sample> out = sample(path, scale, step);
      addSweepPadding(out, f);
      size_t n = 0;
      while (n < out.size() && out[n].r <= start_length_*scale + 1e-6) ++n;
      set.start_size.push_back(n);
      set.paths.push_back(std::move(out));
    }
    return set;
  }
  // Tangent by central difference over a few points, one sided at the ends;
  // the window grows over repeated points so short segments stay defined.
  static double tangent(const std::vector<Point2>& p, size_t i) {
    for (size_t w = 2; w <= p.size(); w *= 2) {
      const size_t a = i > w ? i - w : 0, b = std::min(p.size()-1, i + w);
      const double dx = p[b].x - p[a].x, dy = p[b].y - p[a].y;
      if (std::hypot(dx, dy) > 1e-4) return std::atan2(dy, dx);
    }
    return 0;
  }
  static std::vector<Sample> sample(const std::vector<Point2>& path, double scale,
                                    double step) {
    std::vector<Sample> out;
    double travelled = 0;
    for (size_t i = 0; i < path.size(); ++i) {
      double ds = 0;
      if (i) ds = scale*std::hypot(path[i].x - path[i-1].x, path[i].y - path[i-1].y);
      const double next = i + 1 < path.size() ?
          scale*std::hypot(path[i+1].x - path[i].x, path[i+1].y - path[i].y) : 1e9;
      travelled += ds;
      if (i == 0 || travelled + next > step) {
        out.push_back(makeSample({scale*path[i].x, scale*path[i].y, tangent(path, i)}));
        travelled = 0;
      }
    }
    return out;
  }
 private:
  std::vector<std::vector<Point2>> points_;
  double start_length_ = 1.0;
  std::map<long, Set> cache_;
};

// Rotate samples of a library path into the vehicle frame. For reverse driving
// the body heading is opposite to the direction of travel.
inline Sample placeSample(const Sample& s, double c, double sn, double rotation,
                          bool reverse) {
  Sample out = s;
  out.x = c*s.x - sn*s.y; out.y = sn*s.x + c*s.y;
  out.yaw = s.yaw + rotation + (reverse ? M_PI : 0);
  out.c = c*s.c - sn*s.s; out.s = sn*s.c + c*s.s;
  if (reverse) { out.c = -out.c; out.s = -out.s; }
  return out;
}

// Prediction of what pathFollower and the command bridge do with a path.
struct FollowerModel {
  double lookahead = 0.8, yaw_gain = 2.5, max_yaw_rate = 0.6, max_speed = 0.8;
  double max_accel = 0.5, max_yaw_accel = 1.5, drive_angle = 0.25;
  double stop_distance = 0.3, slow_distance = 1.2;
  // Heading error (rad) up to which the robot drives and turns at the same
  // time. 0: only turn on the spot above drive_angle (original behaviour).
  double arc_angle = 0;
};
// Forward speed, shared by pathFollower and the rollout below so that the
// checked motion is the driven one. error: heading error to the look-ahead
// point at distance d; end: distance to the end of the path.
inline double followerSpeed(const FollowerModel& m, double error, double d, double end,
                            bool turn_in_place) {
  error = std::fabs(error);
  if (d <= m.stop_distance) return 0;
  if (m.arc_angle <= m.drive_angle)
    return error >= m.drive_angle ? 0 : m.max_speed*std::min(1.0, end/m.slow_distance);
  // Slow enough to stop at the end of the path with max_accel.
  const double speed = std::min(m.max_speed, std::sqrt(2*m.max_accel*std::max(0.0, end - 0.1)));
  if (turn_in_place) return error >= m.drive_angle ? 0 : speed;
  if (error >= m.arc_angle) return 0;
  // The arc through the look-ahead point has curvature 2 sin(error)/d: drive no
  // faster than the turn rate limit allows, fading out towards arc_angle.
  const double arc = m.max_yaw_rate*d/(2*std::max(1e-3, std::sin(error)));
  return std::min(speed, arc)*std::min(1.0, (m.arc_angle - error)/0.3);
}
inline std::vector<Sample> rollout(const std::vector<Pose2>& path, const FollowerModel& m,
                                   bool two_way, double v, double w, double duration,
                                   const Footprint& f, bool turn_in_place = false) {
  std::vector<Sample> out;
  Pose2 p{0, 0, 0};
  out.push_back(makeSample(p));
  if (path.empty()) return out;
  const double dt = 0.05;
  size_t id = 0;
  while (id + 1 < path.size() && std::hypot(path[id].x, path[id].y) < m.lookahead) ++id;
  const bool reverse = drivesReverse(std::atan2(path[id].y, path[id].x), two_way);
  for (double t = 0; t < duration; t += dt) {
    while (id + 1 < path.size() &&
           std::hypot(path[id].x - p.x, path[id].y - p.y) < m.lookahead) ++id;
    const double dx = path[id].x - p.x, dy = path[id].y - p.y, d = std::hypot(dx, dy);
    const double end = std::hypot(path.back().x - p.x, path.back().y - p.y);
    const double error = wrapAngle(std::atan2(dy, dx) + (reverse ? M_PI : 0) - p.yaw);
    double tw = std::max(-m.max_yaw_rate, std::min(m.max_yaw_rate, m.yaw_gain*error));
    double tv = followerSpeed(m, error, d, end, turn_in_place);
    if (d < m.stop_distance) tw = 0;
    if (reverse) tv = -tv;
    v += std::max(-m.max_accel*dt, std::min(m.max_accel*dt, tv - v));
    w += std::max(-m.max_yaw_accel*dt, std::min(m.max_yaw_accel*dt, tw - w));
    p.x += v*std::cos(p.yaw + w*dt/2)*dt; p.y += v*std::sin(p.yaw + w*dt/2)*dt;
    p.yaw += w*dt;
    out.push_back(makeSample(p));
  }
  addSweepPadding(out, f);
  return out;
}

// Speed limit for a path that passes obstacles at this clearance (< 0: none
// around): full speed in the open, never below near_speed, so it cannot stop
// the robot. A person stepping in beside the path is met at near_speed.
inline double clearanceSpeed(double clearance, double full_distance, double near_speed,
                             double max_speed) {
  if (clearance < 0 || near_speed >= max_speed || clearance >= full_distance) return max_speed;
  const double t = std::max(0.0, (clearance - 0.15)/std::max(0.05, full_distance - 0.15));
  return near_speed + (max_speed - near_speed)*std::min(1.0, t);
}

// Factor in [1 - weight, 1] applied to a CMU path score: 1 at the preferred
// clearance and beyond, 1 - weight on the edge of the hard safety margin.
inline double clearanceFactor(double clearance, double margin, double preferred,
                              double weight) {
  if (preferred <= margin) return 1.0;
  const double t = (preferred - clearance)/(preferred - margin);
  return 1.0 - std::max(0.0, std::min(1.0, weight))*std::max(0.0, std::min(1.0, t));
}
}  // namespace local_planner
