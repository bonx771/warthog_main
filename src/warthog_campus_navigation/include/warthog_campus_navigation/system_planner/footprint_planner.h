#pragma once
// ROS free glue between localPlanner's scoring loop and the footprint checker.
#include <warthog_campus_navigation/system_planner/footprint_collision.h>
#include <warthog_campus_navigation/system_planner/moving_obstacles.h>
#include <functional>

namespace local_planner {

class FootprintPlanner {
 public:
  Footprint footprint = Footprint::centered(1.52, 1.38, 0.25);
  FollowerModel follower;
  double step = 0.05, rollout_margin = 0.10, rollout_time = 2.0;
  bool use_clearance = true, two_way = true;
  double clearance_weight = 0.5, preferred_clearance = 0.4;
  // Goal within direct_angle (rad) of straight ahead or behind and nothing near:
  // turn to it over direct_turn metres. The library only has directions 10 deg
  // apart, so the robot alternates between two of them. 0: off
  // The turn already under way counts as heading reached direct_damping s later, so
  // the robot steers back in time: it keeps turning long after the command ends.
  double direct_angle = 0, direct_turn = 1.0, direct_damping = 0;
  TrajectoryLibrary library;

  // Moving obstacles, relative to the body centre now. Every path is compared
  // with where they will be when the robot gets there, for mover_horizon s.
  // This only lowers the score of a path: it never leaves the robot without one.
  std::vector<MovingObstacle> movers;
  double mover_speed = 1.0, mover_horizon = 7.0;
  double mover_clearance = 0.6;   // m wanted, on top of the growing uncertainty
  double mover_side = 0;          // > 0: left was chosen last, < 0: right

  struct Stats {
    int candidates = 0, prefilter_rejected = 0, footprint_rejected = 0, valid = 0;
    int groups_rejected = 0;    // by the final rotation / published path / rollout check
    double clearance = -1;      // of the published path, from the real body
  } stats;

  struct Query {
    double scale, range, goal_distance;  // metres; range and goal crop the path
    double v, w;                         // measured motion
    const int* blocked;                  // correspondences count [36*343]
    int blocked_limit;
    const int* group_of;                 // [343]
    std::function<bool(int)> direction_ok;          // rotation index
    std::function<double(int, int)> score;          // rotation index, path
    double goal_direction = 0;                      // rad
    std::function<bool()> direct_ok;                // empty: never go straight to the goal
  };
  struct Result {
    int rotation = -1, group = -1;
    std::vector<Pose2> path;  // exactly the poses to publish
    bool turn_in_place = false;  // no room to drive while turning
    bool direct = false;         // straight to the goal, not from the library
  };

  void setObstacles(const std::vector<Point2>& points, double max_scale) {
    const double half = 3.0*max_scale + footprint.circumscribed(footprint.margin) +
                        preferred_clearance + 0.3;
    field_.build(points, half);
    rotation_ = rotationRange(field_, footprint, footprint.margin, step);
    stats = Stats();
    rejected_.clear();
  }
  const ObstacleField& field() const { return field_; }
  bool currentPoseSafe() const { return rotation_.ccw >= 0; }

  // valid[36*343] is set for trajectories whose whole cropped length is free.
  Result plan(const Query& q, std::vector<char>& valid) {
    const int kPaths = 343, kGroups = 7;
    Result result;
    std::fill(valid.begin(), valid.end(), 0);
    stats = Stats();
    rejected_.clear();
    const auto& set = library.get(q.scale, step, footprint);
    const double crop = std::min(q.range, q.goal_distance);
    if (planDirect(q, crop, &result)) return result;
    result = Result();
    std::vector<double> group_score(36*kGroups, 0.0);

    for (int rot = 0; rot < 36; ++rot) {
      if (!q.direction_ok(rot)) continue;
      const double angle = (10.0*rot - 180.0)*M_PI/180, c = std::cos(angle), s = std::sin(angle);
      int start_state[kGroups];  // -1 unknown, 0 blocked, 1 free
      double start_clearance[kGroups];
      bool reverse[kGroups];
      std::fill(start_state, start_state + kGroups, -1);
      for (int id = 0; id < kPaths; ++id) {
        ++stats.candidates;
        const int g = q.group_of[id];
        const auto& path = set.paths[id];
        const size_t start_end = cropEnd(path, set.start_size[id], crop);
        if (start_state[g] < 0) {
          const double look = lookDirection(path, set.start_size[id], crop) + angle;
          reverse[g] = drivesReverse(look, two_way);
          start_clearance[g] = preferred_clearance;
          start_state[g] = rotationAllowed(look, angle, reverse[g]) &&
              check(path, 0, start_end, c, s, angle, reverse[g], 1, &start_clearance[g]);
        }
        if (q.blocked[kPaths*rot + id] >= q.blocked_limit) { ++stats.prefilter_rejected; continue; }
        double clearance = start_clearance[g];
        // Continue one sample past the start so the seam is covered as well.
        if (!start_state[g] ||
            !check(path, start_end ? start_end - 1 : 0, cropEnd(path, path.size(), crop),
                   c, s, angle, reverse[g], 4, &clearance)) {
          ++stats.footprint_rejected;
          continue;
        }
        ++stats.valid;
        valid[kPaths*rot + id] = 1;
        double score = q.score(rot, id);
        if (use_clearance) score *= clearanceFactor(clearance, footprint.margin,
                                                    preferred_clearance, clearance_weight);
        if (!movers.empty() && score > 0) score *= moverFactor(path, c, s, angle, reverse[g]);
        if (score > 0) group_score[kGroups*rot + g] += score;
      }
    }

    std::vector<int> order;
    for (int i = 0; i < 36*kGroups; ++i) if (group_score[i] > 0) order.push_back(i);
    std::stable_sort(order.begin(), order.end(),
                     [&](int a, int b) { return group_score[a] > group_score[b]; });
    for (int i : order) {
      Result r;
      r.rotation = i/kGroups; r.group = i%kGroups;
      if (confirm(q, crop, &r)) {
        if (movers.empty()) mover_side = 0;
        else if (std::fabs(r.path.back().y) > 0.15) mover_side = r.path.back().y;
        return r;
      }
      ++stats.groups_rejected;
    }
    return result;
  }

  // Obstacle points responsible for some of the rejected trajectories.
  std::vector<Point2> collisionPoints(size_t limit) const {
    std::vector<Point2> out;
    for (const auto& o : field_.points()) {
      bool hit = pointInFootprint(o, makeSample({0, 0, 0}), footprint, footprint.margin);
      for (size_t i = 0; i < rejected_.size() && !hit; ++i)
        hit = pointInFootprint(o, rejected_[i], footprint, footprint.margin);
      if (hit) out.push_back(o);
      if (out.size() >= limit) break;
    }
    return out;
  }

  // Smallest clearance to the moving obstacles while driving a path. at(r):
  // pose of the path r metres from its start. Far away is quickly done: the gap
  // closes no faster than both move, plus the corners of a turning body.
  template <typename F> double moverGap(F at, bool reverse, double enough) const {
    double best = enough;
    for (const auto& o : movers) {
      const double margin = moverMargin(o, footprint, reverse);
      if (margin < 0) continue;
      const double closing = 2.0*mover_speed + std::hypot(o.vx, o.vy) + 0.1;
      for (double t = 0.1; t <= mover_horizon && best > 0;) {
        const Point2 there{static_cast<float>(o.x + o.vx*t), static_cast<float>(o.y + o.vy*t)};
        const double gap = pointClearance(there, makeSample(at(mover_speed*t)), footprint) - o.radius - std::min(margin, 0.10 + 0.06*t);
        t += std::max(0.1, (gap - best)/closing);
        best = std::min(best, gap);
      }
    }
    return best;
  }

 private:
  static size_t cropEnd(const std::vector<Sample>& p, size_t limit, double crop) {
    size_t n = 0;
    while (n < limit && p[n].r <= crop) ++n;
    return std::min(limit, n + 1);  // one beyond: covers the cropped end point
  }
  double moverFactor(const std::vector<Sample>& path, double c, double s, double angle, bool reverse) const {
    size_t i = 0;
    const double gap = moverGap([&](double r) {
      while (i > 0 && path[i].r > r) i = 0;
      while (i + 1 < path.size() && path[i].r < r) ++i;
      const Sample a = placeSample(path[i], c, s, angle, reverse);
      const double beyond = (reverse ? -1 : 1)*std::max(0.0, r - path[i].r);  // straight on after its end
      return Pose2{a.x + beyond*a.c, a.y + beyond*a.s, a.yaw};
    }, reverse, mover_clearance);
    double factor = gap <= 0 ? 0.01 : 0.1 + 0.9*gap/mover_clearance;
    // Not from one side to the other and back: the robot turns too slowly for it.
    if (mover_side*(s*path.back().x + c*path.back().y) < 0) factor *= 0.4;
    return factor;
  }
  double lookDirection(const std::vector<Sample>& p, size_t limit, double crop) const {
    size_t i = 0;
    while (i + 1 < limit && p[i+1].r <= crop && p[i].r < follower.lookahead) ++i;
    return p[i].r > 1e-3 ? std::atan2(p[i].y, p[i].x) : 0;
  }
  // The robot first turns on the spot towards the look-ahead point, then its
  // heading follows the start tangent: both headings must be reachable.
  bool rotationAllowed(double look, double tangent, bool reverse) const {
    if (!rotation_.allows(headingFor(look, reverse)) ||
        !rotation_.allows(headingFor(tangent, reverse))) return false;
    // Close to +-90 deg the follower may pick either driving direction.
    if (two_way && std::fabs(std::fabs(wrapAngle(look)) - M_PI/2) < 0.17)
      return rotation_.allows(headingFor(look, !reverse));
    return true;
  }
  bool check(const std::vector<Sample>& path, size_t begin, size_t end, double c, double s,
             double angle, bool reverse, int clearance_stride, double* clearance) {
    placed_.clear();
    for (size_t i = begin; i < end; ++i) placed_.push_back(placeSample(path[i], c, s, angle, reverse));
    const int hit = field_.firstCollision(placed_, 0, placed_.size(), footprint, footprint.margin);
    if (hit >= 0) {
      if (rejected_.size() < 40 || (rejected_.size() < 120 && begin == 0)) rejected_.push_back(placed_[hit]);
      return false;
    }
    if (use_clearance)
      for (size_t i = 0; i < placed_.size(); i += clearance_stride)
        *clearance = std::min(*clearance, field_.clearance(placed_[i], footprint, *clearance));
    return true;
  }
  // Accepted only when the body passes everything at preferred_clearance or more,
  // as far as the library looks ahead: obstacles are left to the scores above.
  bool planDirect(const Query& q, double crop, Result* r) {
    const bool reverse = drivesReverse(q.goal_direction, two_way);
    const double error = headingFor(q.goal_direction, reverse), sign = reverse ? -1 : 1;
    if (direct_angle <= 0 || !q.direct_ok || std::fabs(error) > direct_angle || !q.direct_ok()) return false;
    std::vector<Sample> samples;
    Pose2 p{0, 0, 0};
    const double ds = 0.0125, lead = std::max(-0.3, std::min(0.3, q.w*direct_damping));
    const auto heading = [&](double travelled) {
      const double r = std::min(1.0, travelled/std::max(ds, direct_turn));
      return error*r - lead*(r < 0.5 ? 2*r : 2 - 2*r);
    };
    for (int i = 0; i*ds <= std::min(3.0*q.scale, crop); ++i) {
      if (i*ds <= q.scale + 1e-6) r->path.push_back(p);
      if (i % 4 == 0) samples.push_back(makeSample(p));
      const double yaw = heading((i + 0.5)*ds);
      p = {p.x + sign*ds*std::cos(yaw), p.y + sign*ds*std::sin(yaw), heading((i + 1)*ds)};
    }
    if (r->path.size() < 2) return false;
    addSweepPadding(samples, footprint);
    if (field_.firstCollision(samples, 0, samples.size(), footprint, footprint.margin) >= 0) return false;
    for (const auto& a : samples)
      if (field_.clearance(a, footprint, preferred_clearance) < preferred_clearance - 1e-6) return false;
    if (!movers.empty()) {
      const double yaw = r->path.back().yaw;
      if (moverGap([&](double d) { return Pose2{sign*d*std::cos(yaw), sign*d*std::sin(yaw), yaw}; }, reverse, 1.0) < 0.3) return false;
    }
    r->direct = true;
    r->rotation = static_cast<int>(std::lround(q.goal_direction*18/M_PI + 18)) % 36;
    r->group = 3;  // nearest straight group, for the caller's bookkeeping only
    return confirmPath(q, reverse ? M_PI : 0, r);
  }
  // Last check, on the published poses themselves and against every point.
  bool confirm(const Query& q, double crop, Result* r) {
    int id = 0;
    while (q.group_of[id] != r->group) ++id;
    const double angle = (10.0*r->rotation - 180.0)*M_PI/180, c = std::cos(angle), s = std::sin(angle);
    const auto& raw = library.raw(id);
    std::vector<Point2> cut;
    for (const auto& p : raw) {
      const double d = std::hypot(p.x, p.y);
      if (d > 1.0 + 1e-4 || d*q.scale > crop) break;
      cut.push_back(p);
    }
    if (cut.empty()) return false;
    for (const auto& p : cut)
      r->path.push_back({q.scale*(c*p.x - s*p.y), q.scale*(s*p.x + c*p.y), 0});
    const bool reverse = drivesReverse(pathDirection(r->path, angle), two_way);
    for (size_t i = 0; i < cut.size(); ++i)
      r->path[i].yaw = wrapAngle(TrajectoryLibrary::tangent(raw, i) + angle + (reverse ? M_PI : 0));
    return confirmPath(q, angle, r);
  }
  double pathDirection(const std::vector<Pose2>& path, double tangent) const {
    double look = tangent;
    for (const auto& p : path) {
      if (std::hypot(p.x, p.y) > 1e-3) look = std::atan2(p.y, p.x);
      if (std::hypot(p.x, p.y) >= follower.lookahead) break;
    }
    return look;
  }
  // tangent: direction of travel at the start of the path.
  bool confirmPath(const Query& q, double tangent, Result* r) {
    const double look = pathDirection(r->path, tangent);
    const bool reverse = drivesReverse(look, two_way);
    if (!rotationAllowed(look, tangent, reverse)) return false;
    std::vector<Sample> samples;
    for (const auto& p : r->path) samples.push_back(makeSample(p));
    addSweepPadding(samples, footprint);
    if (firstCollisionExact(field_.points(), samples, footprint, footprint.margin) >= 0) return false;
    // Motion already under way (speed, turn rate) before the path is reached.
    const auto free = [&](bool turn_in_place) {
      const auto motion = rollout(r->path, follower, two_way, q.v, q.w, rollout_time, footprint,
                                  turn_in_place);
      return field_.firstCollision(motion, 0, motion.size(), footprint, rollout_margin) < 0;
    };
    // Where an arc does not fit, turning on the spot first may still do.
    if (!free(false)) {
      if (follower.arc_angle <= follower.drive_angle || !free(true)) return false;
      r->turn_in_place = true;
    }
    stats.clearance = field_.empty() ? -1 : clearanceExact(field_.points(), samples, footprint);
    return true;
  }
  ObstacleField field_;
  RotationRange rotation_;
  std::vector<Sample> placed_, rejected_;
};
}  // namespace local_planner
