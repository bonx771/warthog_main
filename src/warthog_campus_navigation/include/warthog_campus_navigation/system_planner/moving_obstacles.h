#pragma once
// Moving obstacles: found in the registered LiDAR scan and used to slow down
// early. ROS free, see moving_obstacle_tracker.cpp and localPlanner.cpp.
//
// localPlanner only knows where things are now and only up to 5 m away. The
// tracker looks farther (16 m) and measures velocities; movingSpeedLimit() then
// lowers the speed when robot and obstacle are going to meet, but never stops
// the robot. FootprintPlanner::movers prefers paths that pass them clear.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

#include <warthog_campus_navigation/system_planner/footprint_collision.h>

namespace local_planner {
struct ScanPoint { float x, y, z; };                       // odom
struct MovingObstacle { double x, y, vx, vy, radius; int id; };

class MovingObstacleTracker {
 public:
  double range = 16.0;         // m from the LiDAR
  double min_speed = 0.3;      // m/s
  double confirm_time = 0.4;   // s of steady motion before it is reported
  double window = 1.0;         // s used to measure the velocity
  double min_shift = 0.35;     // m both ends have moved within the window
  double lost_time = 0.5;      // s it is still predicted after the last sight
  double max_size = 2.5;       // m, longer things are walls, hedges, cars
  double min_height = 0.3;     // m of upright surface within one 0.2 m cell
  double below = 1.6, above = 0.8;  // m around the LiDAR that are looked at
  int min_points = 5;

  void clear() { tracks_.clear(); last_ = -1; }
  // Scan in odom, LiDAR position in odom at the time of the scan.
  void update(const std::vector<ScanPoint>& points, double sx, double sy, double sz, double now) {
    if (now == last_) return;
    if (now < last_ || now - last_ > 2.0) tracks_.clear();
    last_ = now;
    cluster(points, sx, sy, sz);
    associate(now);
    std::vector<Track> keep;
    for (auto& t : tracks_) if (now - t.seen <= lost_time) keep.push_back(std::move(t));
    tracks_.swap(keep);
    for (auto& t : tracks_) estimate(t, now);
  }
  // Confirmed moving obstacles, predicted to the time of the last scan.
  std::vector<MovingObstacle> moving() const {
    std::vector<MovingObstacle> out;
    for (const auto& t : tracks_) if (t.moving) {
      const double age = last_ - t.fit_time;
      out.push_back({t.x + t.vx*age, t.y + t.vy*age, t.vx, t.vy, t.radius, t.id});
    }
    return out;
  }
  size_t tracks() const { return tracks_.size(); }
  // Points of the last scan on nearly upright surfaces. They are all the tracker
  // looks at, a tenth of the scan or less, and enough to run it again later.
  static constexpr double kUpright = 0.15;
  std::vector<ScanPoint> uprightPoints(const std::vector<ScanPoint>& points, double sx, double sy, double sz) const {
    std::unordered_map<int64_t, std::pair<float, float>> cells;
    const auto of = [](const ScanPoint& p) { return key(static_cast<int>(std::floor(p.x/kCell)), static_cast<int>(std::floor(p.y/kCell))); };
    for (const auto& p : points) if (looksAt(p, sx, sy, sz)) {
      auto& c = cells.emplace(of(p), std::make_pair(p.z, p.z)).first->second;
      c.first = std::min(c.first, p.z); c.second = std::max(c.second, p.z);
    }
    std::vector<ScanPoint> out;
    for (const auto& p : points) if (looksAt(p, sx, sy, sz)) {
      const auto& c = cells.at(of(p));
      if (c.second - c.first >= std::min(kUpright, min_height)) out.push_back(p);
    }
    return out;
  }

 private:
  struct Cluster { double x, y, x0, x1, y0, y1; bool partial, used; };
  struct Seen { double t, x, y, x0, x1, y0, y1; };
  struct Track {
    int id = 0;
    double seen = 0, x = 0, y = 0, vx = 0, vy = 0, fit_time = 0, radius = 0.3, steady_since = -1;
    double last_x = 0, last_y = 0;
    bool moving = false;
    std::deque<Seen> history;
  };
  struct Cell { double low = 1e9, high = -1e9, sum_x = 0, sum_y = 0, x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9; int n = 0; int label = -1; };
  static constexpr double kCell = 0.2;
  static constexpr int kBins = 720;

  static int64_t key(int x, int y) { return (static_cast<int64_t>(x) << 32) ^ (static_cast<int64_t>(y) & 0xffffffffLL); }
  bool looksAt(const ScanPoint& p, double sx, double sy, double sz) const {
    const double d = std::hypot(p.x - sx, p.y - sy), h = p.z - sz;
    return d <= range + 1.0 && h >= -below - 0.2*d && h <= above + 0.1*d;
  }
  static int bin(double angle) {
    const int b = static_cast<int>(std::floor(angle*kBins/(2*M_PI)));
    return ((b % kBins) + kBins) % kBins;
  }

  // Upright things of limited size. Sloping ground is no candidate: within one
  // cell its points are at nearly the same height, whatever the slope.
  void cluster(const std::vector<ScanPoint>& points, double sx, double sy, double sz) {
    std::unordered_map<int64_t, Cell> cells;
    for (const auto& p : points) {
      if (!looksAt(p, sx, sy, sz)) continue;
      Cell& c = cells[key(static_cast<int>(std::floor(p.x/kCell)), static_cast<int>(std::floor(p.y/kCell)))];
      c.low = std::min(c.low, static_cast<double>(p.z)); c.high = std::max(c.high, static_cast<double>(p.z));
      c.x0 = std::min(c.x0, static_cast<double>(p.x)); c.x1 = std::max(c.x1, static_cast<double>(p.x));
      c.y0 = std::min(c.y0, static_cast<double>(p.y)); c.y1 = std::max(c.y1, static_cast<double>(p.y));
      c.sum_x += p.x; c.sum_y += p.y; ++c.n;
    }
    for (auto it = cells.begin(); it != cells.end();)
      if (it->second.high - it->second.low < min_height) it = cells.erase(it); else ++it;

    // Nearest upright surface per direction, to see what is partly hidden.
    std::vector<float> nearest(kBins, 1e9f);
    for (const auto& c : cells) {
      const double x = c.second.sum_x/c.second.n - sx, y = c.second.sum_y/c.second.n - sy, d = std::hypot(x, y);
      const double a = std::atan2(y, x), half = std::min(0.5, 0.5*kCell/std::max(0.2, d));
      for (int b = static_cast<int>(std::floor((a - half)*kBins/(2*M_PI))); b <= std::floor((a + half)*kBins/(2*M_PI)); ++b) {
        float& n = nearest[((b % kBins) + kBins) % kBins];
        n = std::min(n, static_cast<float>(d));
      }
    }

    clusters_.clear();
    std::vector<int64_t> stack;
    int label = 0;
    for (auto& seed : cells) {
      if (seed.second.label >= 0) continue;
      Cluster c{0, 0, 1e9, -1e9, 1e9, -1e9, false, false};
      int n = 0;
      double far = 0, close = 1e9, turn0 = 0, turn1 = 0;
      const double base = std::atan2(seed.second.sum_y/seed.second.n - sy, seed.second.sum_x/seed.second.n - sx);
      seed.second.label = label;
      stack.assign(1, seed.first);
      while (!stack.empty()) {
        const int64_t k = stack.back(); stack.pop_back();
        const Cell& e = cells[k];
        c.x += e.sum_x; c.y += e.sum_y; n += e.n;
        c.x0 = std::min(c.x0, e.x0); c.x1 = std::max(c.x1, e.x1);
        c.y0 = std::min(c.y0, e.y0); c.y1 = std::max(c.y1, e.y1);
        const double px = e.sum_x/e.n - sx, py = e.sum_y/e.n - sy, d = std::hypot(px, py);
        far = std::max(far, d); close = std::min(close, d);
        const double turn = wrapAngle(std::atan2(py, px) - base), half = 0.5*kCell/std::max(0.2, d);
        turn0 = std::min(turn0, turn - half); turn1 = std::max(turn1, turn + half);
        const int ix = static_cast<int>(k >> 32), iy = static_cast<int32_t>(k & 0xffffffffLL);
        for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) {
          const auto it = cells.find(key(ix + i, iy + j));
          if (it != cells.end() && it->second.label < 0) { it->second.label = label; stack.push_back(it->first); }
        }
      }
      ++label;
      if (n < min_points || far > range || std::hypot(c.x1 - c.x0, c.y1 - c.y0) > max_size) continue;
      c.x /= n; c.y /= n;
      // Next to something nearer: only a part of it is seen, and that part
      // wanders while the robot drives. Such a view says nothing about motion.
      const double step = 2*M_PI/kBins;
      for (int k = 1; k <= 4 && !c.partial; ++k)
        c.partial = nearest[bin(base + turn0 - k*step)] < close - 0.3 || nearest[bin(base + turn1 + k*step)] < close - 0.3;
      clusters_.push_back(c);
    }
  }

  void associate(double now) {
    struct Pair { double d; size_t t, c; };
    std::vector<Pair> pairs;
    for (size_t i = 0; i < tracks_.size(); ++i) {
      const Track& t = tracks_[i];
      const double age = now - t.seen, x = t.last_x + t.vx*age, y = t.last_y + t.vy*age;
      for (size_t j = 0; j < clusters_.size(); ++j) {
        const double d = std::hypot(clusters_[j].x - x, clusters_[j].y - y);
        if (d < 0.4 + 2.0*std::min(age, 0.3)) pairs.push_back({d, i, j});
      }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.d < b.d; });
    std::vector<char> taken(tracks_.size(), 0);
    for (const auto& p : pairs) {
      Cluster& c = clusters_[p.c];
      if (taken[p.t] || c.used) continue;
      taken[p.t] = 1; c.used = true;
      add(tracks_[p.t], c, now);
    }
    for (const auto& c : clusters_) if (!c.used) {
      tracks_.emplace_back();
      tracks_.back().id = next_id_++;
      add(tracks_.back(), c, now);
    }
  }
  static void add(Track& t, const Cluster& c, double now) {
    t.seen = now; t.last_x = c.x; t.last_y = c.y;
    if (!c.partial) t.history.push_back({now, c.x, c.y, c.x0, c.x1, c.y0, c.y1});
  }

  // Straight line through the last positions. Both ends of the object have to
  // move along: a wall that comes into view grows at one end only.
  void estimate(Track& t, double now) {
    while (!t.history.empty() && now - t.history.front().t > window) t.history.pop_front();
    const auto& h = t.history;
    const bool fresh = !h.empty() && h.back().t == now;
    if (!fresh) {   // hidden for a moment: keep the last estimate for a while
      if (now - t.fit_time > lost_time) { t.moving = false; t.steady_since = -1; t.vx = t.vy = 0; }
      return;
    }
    bool ok = h.size() >= 4 && h.back().t - h.front().t >= 0.75*confirm_time;
    if (ok) {
      double mt = 0;
      for (const auto& s : h) mt += s.t/h.size();
      double tt = 0, m[6] = {0}, v[6] = {0};
      for (const auto& s : h) {
        const double e[6] = {s.x, s.y, s.x0, s.x1, s.y0, s.y1};
        tt += (s.t - mt)*(s.t - mt);
        for (int i = 0; i < 6; ++i) { m[i] += e[i]/h.size(); v[i] += (s.t - mt)*e[i]; }
      }
      for (double& e : v) e /= tt;
      double miss = 0;
      for (const auto& s : h)
        miss += (std::pow(s.x - m[0] - v[0]*(s.t - mt), 2) + std::pow(s.y - m[1] - v[1]*(s.t - mt), 2))/h.size();
      const double speed = std::hypot(v[0], v[1]), ux = v[0]/std::max(1e-6, speed), uy = v[1]/std::max(1e-6, speed);
      const double low = ux*v[ux > 0 ? 2 : 3] + uy*v[uy > 0 ? 4 : 5], high = ux*v[ux > 0 ? 3 : 2] + uy*v[uy > 0 ? 5 : 4];
      // The shift has to stand out from the noise of the outline: leaves, legs,
      // corners that turn into view.
      ok = speed >= min_speed && std::min(low, high) > 0.6*speed && std::sqrt(miss) < 0.10 &&
           std::min(low, high)*(h.back().t - h.front().t) > min_shift;
      if (ok) {
        const Seen& s = h.back();
        t.vx = v[0]; t.vy = v[1]; t.fit_time = now;
        t.x = 0.5*(s.x0 + s.x1); t.y = 0.5*(s.y0 + s.y1);
        t.radius = std::max(0.3, 0.5*std::max(s.x1 - s.x0, s.y1 - s.y0));
      }
    }
    if (!ok) {
      // Tolerate a short disturbance of something that was moving steadily.
      if (!t.moving || now - t.fit_time > 0.3) { t.moving = false; t.steady_since = -1; t.vx = t.vy = 0; }
      return;
    }
    if (t.steady_since < 0) t.steady_since = now;
    t.moving = t.moving || now - t.steady_since >= 0.25*confirm_time;
  }

  std::vector<Cluster> clusters_;
  std::vector<Track> tracks_;
  double last_ = -1;
  int next_id_ = 1;
};

// Largest margin to ask for around an obstacle: not more than there is now, so
// that somebody walking beside the robot is no reason to act. -1: ignore it, it
// is behind the robot and has to pass by itself.
inline double moverMargin(const MovingObstacle& o, const Footprint& body, bool reverse) {
  if ((reverse ? -1 : 1)*o.x < -(reverse ? body.front : body.rear)) return -1;
  const Point2 at{static_cast<float>(o.x), static_cast<float>(o.y)};
  return std::max(0.0, pointClearance(at, makeSample({0, 0, 0}), body) - o.radius - 0.05);
}

struct MovingLimit { double speed; int id; double time; };  // id < 0: no limit

// Highest speed in [floor, full] at which the body stays clear of the predicted
// obstacles for `horizon` seconds; floor when there is none, never less.
// Obstacles are relative to the body centre, v and w the measured motion.
// Two courses are checked: along the path, and the turn under way, because the
// robot follows a new path only 1-2 s later. Whoever keeps the distance, moves
// away or catches up from behind is no reason to slow down.
inline MovingLimit movingSpeedLimit(const std::vector<Pose2>& path, bool reverse, double v, double w,
                                    const std::vector<MovingObstacle>& obstacles, const Footprint& body,
                                    double full, double floor, double horizon, bool turning = true) {
  MovingLimit out{full, -1, -1};
  floor = std::min(floor, full);
  if (obstacles.empty() || path.size() < 2 || floor <= 0) return out;
  const double dt = 0.1, sign = reverse ? -1 : 1;
  std::vector<double> length(path.size(), 0);
  for (size_t i = 1; i < path.size(); ++i)
    length[i] = length[i-1] + std::hypot(path[i].x - path[i-1].x, path[i].y - path[i-1].y);
  const auto meets = [&](double target, int* id) {
    // Clearance to an obstacle ahead or beside, far away when it is behind.
    const auto gap = [&](const MovingObstacle& o, double t, const Sample& p) {
      const Point2 at{static_cast<float>(o.x + o.vx*t), static_cast<float>(o.y + o.vy*t)};
      const double along = sign*(p.c*(at.x - p.x) + p.s*(at.y - p.y));
      return along < -(reverse ? body.front : body.rear) ? 1e6 : pointClearance(at, p, body);
    };
    const Sample here = makeSample({0, 0, 0});
    double speed = std::max(0.0, sign*v), s = 0;
    Pose2 turn{0, 0, 0};
    size_t k = 0;
    for (double t = dt; t <= horizon + 1e-6; t += dt) {
      // 0.2 s until the wheels react, then the ramps of the follower.
      if (t > 0.2) speed += std::max(-1.2*dt, std::min(0.5*dt, target - speed));
      s += speed*dt;
      const double rate = w*std::exp(-t);
      turn.x += sign*speed*std::cos(turn.yaw)*dt; turn.y += sign*speed*std::sin(turn.yaw)*dt; turn.yaw += rate*dt;
      while (k + 1 < path.size() && length[k] < s) ++k;
      Pose2 on = path[k];
      if (s > length[k]) {  // beyond the path: straight on
        on.x += sign*(s - length[k])*std::cos(on.yaw); on.y += sign*(s - length[k])*std::sin(on.yaw);
      }
      const Sample a = makeSample(on), b = makeSample(turn);
      for (const auto& o : obstacles) {
        const double now = gap(o, 0, here);
        if (now > 1e5) continue;  // behind: whoever comes from there has to pass
        const double need = std::min(o.radius + 0.15 + 0.08*t, now - 0.05);
        if (std::min(gap(o, t, a), turning ? gap(o, t, b) : 1e6) < need) { *id = o.id; return t; }
      }
    }
    return -1.0;
  };
  int id = -1;
  const double first = meets(full, &id);
  if (first < 0) return out;
  out.id = id; out.time = first; out.speed = floor;
  for (double speed = full - 0.1; speed > floor; speed -= 0.1)
    if (meets(speed, &id) < 0) { out.speed = speed; break; }
  return out;
}
}  // namespace local_planner
