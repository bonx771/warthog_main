#pragma once
// ROS free glue between localPlanner's scoring loop and the footprint checker.
#include <warthog_campus_navigation/system_planner/footprint_collision.h>
#include <functional>

namespace local_planner {

class FootprintPlanner {
 public:
  Footprint footprint = Footprint::centered(1.52, 1.38, 0.25);
  FollowerModel follower;
  double step = 0.05, rollout_margin = 0.10, rollout_time = 2.0;
  bool use_clearance = true, two_way = true;
  double clearance_weight = 0.5, preferred_clearance = 0.4;
  TrajectoryLibrary library;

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
  };
  struct Result {
    int rotation = -1, group = -1;
    std::vector<Pose2> path;  // exactly the poses to publish
    bool turn_in_place = false;  // no room to drive while turning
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
      if (confirm(q, crop, &r)) return r;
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

 private:
  static size_t cropEnd(const std::vector<Sample>& p, size_t limit, double crop) {
    size_t n = 0;
    while (n < limit && p[n].r <= crop) ++n;
    return std::min(limit, n + 1);  // one beyond: covers the cropped end point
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
    std::vector<Sample> samples;
    double look = angle;
    for (const auto& p : r->path) {
      if (std::hypot(p.x, p.y) > 1e-3) look = std::atan2(p.y, p.x);
      if (std::hypot(p.x, p.y) >= follower.lookahead) break;
    }
    const bool reverse = drivesReverse(look, two_way);
    if (!rotationAllowed(look, angle, reverse)) return false;
    for (size_t i = 0; i < cut.size(); ++i) {
      r->path[i].yaw = wrapAngle(TrajectoryLibrary::tangent(raw, i) + angle + (reverse ? M_PI : 0));
      samples.push_back(makeSample(r->path[i]));
    }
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
