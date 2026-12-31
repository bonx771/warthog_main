#include <gtest/gtest.h>
#include <warthog_campus_navigation/system_planner/footprint_collision.h>
#include <warthog_campus_navigation/system_planner/footprint_planner.h>
#include <warthog_campus_navigation/system_planner/obstacle_memory.h>
#include <chrono>
#include <fstream>
#include <random>
using namespace local_planner;
namespace {
const double kL = 1.52, kW = 1.38, kM = 0.25, kStep = 0.05;
const Footprint kFoot = Footprint::centered(kL, kW, kM);
ObstacleField field(const std::vector<Point2>& p) { ObstacleField f; f.build(p, 6.0); return f; }
std::vector<Sample> straight(double length, bool reverse = false) {
  std::vector<Sample> s;
  for (double x = 0; x <= length + 1e-9; x += kStep) s.push_back(makeSample({reverse ? -x : x, 0, 0}));
  addSweepPadding(s, kFoot);
  return s;
}
// Checks fast and brute force versions together.
bool hit(const std::vector<Sample>& s, const std::vector<Point2>& o) {
  const bool fast = field(o).firstCollision(s, 0, s.size(), kFoot, kM) >= 0;
  EXPECT_EQ(firstCollisionExact(o, s, kFoot, kM) >= 0, fast);
  return fast;
}
std::vector<std::vector<Point2>> library() {
  std::ifstream in(std::string(PATH_FOLDER) + "/paths.ply");
  std::string line;
  while (std::getline(in, line) && line.find("end_header") == std::string::npos) {}
  std::vector<std::vector<Point2>> out(343);
  float x, y, z; int id, g;
  while (in >> x >> y >> z >> id >> g) out[id].push_back({x, y});
  return out;
}
}  // namespace

TEST(Footprint, C01_ObstacleOnCentreLine) { EXPECT_TRUE(hit(straight(3), {{2, 0}})); }
TEST(Footprint, C02_BesideCentreLineInsideBody) {
  // 0.60 m aside: outside the 0.5625 m radius of correspondences.txt at scale 1.25
  EXPECT_TRUE(hit(straight(3), {{2, 0.60}}));
  EXPECT_TRUE(hit(straight(3), {{2, -0.68}}));
}
TEST(Footprint, C03_ExactlyOnTheBoundary) {
  const Sample p = makeSample({0, 0, 0});
  const float bx = kL/2 + kM, by = kW/2 + kM;
  EXPECT_TRUE(pointInFootprint({bx, 0}, p, kFoot, kM));
  EXPECT_TRUE(pointInFootprint({0, -by}, p, kFoot, kM));
  EXPECT_TRUE(pointInFootprint({bx, by}, p, kFoot, kM));
  EXPECT_FALSE(pointInFootprint({bx + 0.001f, 0}, p, kFoot, kM));
  EXPECT_FALSE(pointInFootprint({0, by + 0.001f}, p, kFoot, kM));
}
TEST(Footprint, C04_OutsideTheMargin) {
  EXPECT_FALSE(hit(straight(3), {{2, 0.95}, {2, -0.95}}));
  EXPECT_FALSE(hit(straight(3), {{4.05, 0}}));
}
TEST(Footprint, C05_SinglePointIsEnough) { EXPECT_TRUE(hit(straight(3), {{1.777, 0.333}})); }
TEST(Footprint, C06_NarrowCorridor) {
  std::vector<Point2> narrow, wide;
  for (float x = 1.5; x < 3; x += 0.05)
    for (float s : {-1.f, 1.f}) { narrow.push_back({x, s*0.90f}); wide.push_back({x, s*0.96f}); }
  EXPECT_TRUE(hit(straight(3), narrow));   // 1.80 m < 1.88 m
  EXPECT_FALSE(hit(straight(3), wide));    // 1.92 m
}
TEST(Footprint, C07_CornerOfACurvedPath) {
  TrajectoryLibrary lib; lib.load(library(), 1.0);
  const auto& set = lib.get(1.25, kStep, kFoot);
  const auto& path = set.paths[342];  // sharpest left
  // Just inside the outer front and rear corner of the body at a curved pose,
  // while more than half a body width away from the centre line.
  for (double corner : {1.0, -1.0}) {
    const Sample& p = path[path.size()*2/3];
    const double lx = corner*(kL/2 + kM - 0.02), ly = -(kW/2 + kM - 0.02);
    const Point2 o{static_cast<float>(p.x + p.c*lx - p.s*ly), static_cast<float>(p.y + p.s*lx + p.c*ly)};
    double nearest = 1e9;
    for (const auto& q : path) nearest = std::min(nearest, std::hypot(q.x - o.x, q.y - o.y));
    EXPECT_GT(nearest, 0.5625);  // the correspondence table does not see it
    EXPECT_TRUE(hit(path, {o}));
  }
}
TEST(Footprint, C08_RotationInPlace) {
  // 1.30 m ahead: outside the front (1.01) but inside the corner circle (1.38)
  const auto front = rotationRange(field({{1.30, 0}}), kFoot, kM, kStep);
  EXPECT_GT(front.ccw, 0.3); EXPECT_LT(front.ccw, 0.8);
  EXPECT_NEAR(front.ccw, front.cw, 1e-6);
  EXPECT_FALSE(front.allows(M_PI/2)); EXPECT_FALSE(front.allows(-M_PI/2));
  EXPECT_TRUE(rotationRange(field({{1.45, 0}}), kFoot, kM, kStep).allows(M_PI));
  EXPECT_LT(rotationRange(field({{0.9, 0}}), kFoot, kM, kStep).ccw, 0);
}
TEST(Footprint, C09_Reverse) {
  EXPECT_TRUE(hit(straight(3, true), {{-2, 0.5}}));
  EXPECT_FALSE(hit(straight(3, true), {{2, 0.5}}));
  EXPECT_TRUE(drivesReverse(M_PI, true)); EXPECT_FALSE(drivesReverse(M_PI, false));
  EXPECT_NEAR(0, headingFor(M_PI, true), 1e-9);
  // Asymmetric body: 0.3 m longer at the front. Travelling to -x the front
  // trails, so only the short rear side leads.
  Footprint f = kFoot; f.front += 0.3;
  const Sample s = placeSample(makeSample({2, 0, 0}), std::cos(M_PI), std::sin(M_PI), M_PI, true);
  EXPECT_NEAR(-2, s.x, 1e-9); EXPECT_NEAR(1, s.c, 1e-9);
  EXPECT_FALSE(pointInFootprint({-3.2, 0}, s, f, kM));
  EXPECT_TRUE(pointInFootprint({-0.8, 0}, s, f, kM));
}
TEST(Footprint, C10_ScaleNeverChangesTheBody) {
  TrajectoryLibrary lib; lib.load(library(), 1.0);
  for (double scale : {1.25, 1.0, 0.75}) {
    const auto& path = lib.get(scale, kStep, kFoot).paths[171];  // straight ahead
    EXPECT_NEAR(3*scale, path.back().r, 0.02);
    const float x = 2*scale;
    EXPECT_TRUE(hit(path, {{x, 0.93f}})) << scale;   // half width 0.69 + 0.25 = 0.94
    EXPECT_FALSE(hit(path, {{x, 0.96f}})) << scale;
    for (size_t i = 1; i < path.size(); ++i)
      EXPECT_LE(std::hypot(path[i].x - path[i-1].x, path[i].y - path[i-1].y), kStep + 1e-6);
  }
}
TEST(Footprint, C11_ObstacleBetweenSamples) {
  // Deliberately coarse: 0.5 m and 40 degrees between two poses. Every point
  // touched by a densely interpolated body must be found.
  std::mt19937 rng(4); std::uniform_real_distribution<double> u(-2.5, 2.5), a(-0.7, 0.7);
  int touched = 0;
  for (int n = 0; n < 3000; ++n) {
    const Pose2 p{0, 0, 0}, q{0.5*std::cos(a(rng)), 0.5*std::sin(a(rng)), a(rng)};
    std::vector<Sample> s{makeSample(p), makeSample(q)};
    addSweepPadding(s, kFoot);
    const Point2 o{static_cast<float>(u(rng)), static_cast<float>(u(rng))};
    bool dense = false;
    for (int k = 0; k <= 200; ++k) {
      const double t = k/200.0;
      dense = dense || pointInFootprint(o, makeSample({t*q.x, t*q.y, t*q.yaw}), kFoot, kM);
    }
    touched += dense;
    if (dense) { EXPECT_TRUE(firstCollisionExact({o}, s, kFoot, kM) >= 0); }
  }
  EXPECT_GT(touched, 500);
}
TEST(Footprint, FastCheckerEqualsBruteForce) {
  TrajectoryLibrary lib; lib.load(library(), 1.0);
  std::mt19937 rng(7); std::uniform_real_distribution<float> u(-5, 5);
  int hits = 0, total = 0;
  for (int trial = 0; trial < 12; ++trial) {
    std::vector<Point2> o;
    for (int c = 0; c < 6; ++c) { const float x = u(rng), y = u(rng);
      for (int k = 0; k < 20; ++k) o.push_back({x + u(rng)*0.04f, y + u(rng)*0.04f}); }
    const ObstacleField f = field(o);
    const auto& set = lib.get(trial % 2 ? 1.25 : 0.75, kStep, kFoot);
    for (int id = 0; id < 343; id += 9) for (int rot = 0; rot < 36; rot += 5) {
      const double ang = rot*M_PI/18, c = std::cos(ang), s = std::sin(ang);
      std::vector<Sample> p;
      for (const auto& e : set.paths[id]) p.push_back(placeSample(e, c, s, ang, rot % 2));
      const int fast = f.firstCollision(p, 0, p.size(), kFoot, kM);
      ASSERT_EQ(firstCollisionExact(o, p, kFoot, kM), fast);
      hits += fast >= 0; ++total;
    }
  }
  EXPECT_GT(hits, total/10); EXPECT_LT(hits, total*9/10);
}
TEST(Footprint, ClearanceMatchesExactValue) {
  std::mt19937 rng(9); std::uniform_real_distribution<float> u(-2, 2);
  for (int n = 0; n < 2000; ++n) {
    const std::vector<Point2> o{{u(rng), u(rng)}};
    const Sample p = makeSample({0.1, -0.2, 0.4});
    const double exact = pointClearance(o[0], p, kFoot);
    if (exact > 0) { EXPECT_NEAR(std::min(0.6, exact), field(o).clearance(p, kFoot, 0.6), 0.12); }
  }
  EXPECT_DOUBLE_EQ(1.0, clearanceFactor(0.5, 0.25, 0.4, 0.5));
  EXPECT_DOUBLE_EQ(0.5, clearanceFactor(0.25, 0.25, 0.4, 0.5));
}
TEST(Footprint, RolloutIncludesMotionBeforeTheTurn) {
  // At 0.8 m/s a path to the left does not stop the forward motion at once.
  std::vector<Pose2> left; for (double y = 0; y <= 1.25; y += 0.05) left.push_back({0, y, M_PI/2});
  const auto s = rollout(left, FollowerModel(), true, 0.8, 0, 2.0, kFoot);
  double x = 0; for (const auto& p : s) x = std::max(x, p.x);
  EXPECT_GT(x, 0.3); EXPECT_LT(x, 0.8);
  const auto still = rollout(left, FollowerModel(), true, 0, 0, 2.0, kFoot);
  x = 0; for (const auto& p : still) x = std::max(x, p.x);
  EXPECT_LT(x, 0.1);
}
TEST(Follower, DrivesWhileTurning) {
  FollowerModel m; m.max_speed = 1.0; m.max_yaw_rate = 0.5;
  EXPECT_EQ(0, followerSpeed(m, 0.5, 0.8, 2, false));  // off by default
  m.arc_angle = 1.0;
  EXPECT_DOUBLE_EQ(1.0, followerSpeed(m, 0, 0.8, 2, false));
  EXPECT_NEAR(0.417, followerSpeed(m, 0.5, 0.8, 2, false), 0.01);  // 0.5 rad/s on the arc
  EXPECT_DOUBLE_EQ(followerSpeed(m, 0.5, 0.8, 2, false), followerSpeed(m, -0.5, 0.8, 2, false));
  EXPECT_EQ(0, followerSpeed(m, 1.0, 0.8, 2, false));
  EXPECT_EQ(0, followerSpeed(m, 0.5, 0.8, 2, true));   // no room for an arc
  EXPECT_NEAR(std::sqrt(0.5), followerSpeed(m, 0, 0.6, 0.6, false), 1e-9);  // can stop in time
  EXPECT_EQ(0, followerSpeed(m, 0, 0.3, 0.3, false));
}
TEST(Follower, SpeedLimitBesideObstaclesNeverStops) {
  EXPECT_DOUBLE_EQ(1.0, clearanceSpeed(-1, 0.8, 0.5, 1.0));
  EXPECT_DOUBLE_EQ(1.0, clearanceSpeed(0.8, 0.8, 0.5, 1.0));
  EXPECT_DOUBLE_EQ(0.5, clearanceSpeed(0.0, 0.8, 0.5, 1.0));
  EXPECT_DOUBLE_EQ(0.4, clearanceSpeed(0.0, 0.8, 0.5, 0.4));
}
TEST(Memory, PersonSteppingIntoTheBlindZoneIsKept) {
  // Walks in from the side, then vanishes 1 m in front of the LiDAR.
  ObstacleMemory m; double t = 10; int n = 0;
  const auto count = [&]() { n = 0; m.hidden(0, 0, [&](float, float, float) { ++n; }); return n; };
  for (float y = -2; y < -0.35f; y += 0.1f, t += 0.1) {
    std::vector<ObstaclePoint> seen;
    for (float d = -0.2f; d <= 0.2f; d += 0.05f) seen.push_back({1.0f, y + d, 1.0f});
    m.update(seen, 0, 0, 0, t);
  }
  for (int i = 0; i < 30; ++i, t += 0.1) m.update({}, 0, 0, 0, t);
  EXPECT_GT(count(), 0);
  for (int i = 0; i < 20; ++i, t += 0.1) m.update({}, 0, 0, 0, t);
  EXPECT_EQ(0, count());  // and not forever
}
TEST(Memory, C12_LowObstacleEnteringTheBlindZoneIsKept) {
  ObstacleMemory m;
  EXPECT_TRUE(m.view.visible(2.8, 0.9, 0.2)); EXPECT_FALSE(m.view.visible(1.5, 0.9, 0.2));
  double t = 100, x = 0; int kept = 0;
  for (; x < 1.6; x += 0.05, t += 0.1) {  // drive past an object at (2.8, 0.9)
    std::vector<ObstaclePoint> seen;
    if (m.view.visible(2.8 - x, 0.9, 0.2)) seen.push_back({2.8f, 0.9f, 0.2f});
    m.update(seen, x, 0, 0, t);
  }
  for (int i = 0; i < 10; ++i, t += 0.1) m.update({}, x, 0, 0, t);
  m.hidden(x, 0, [&](float, float, float) { ++kept; });
  EXPECT_EQ(1, kept);
  for (; x < 7; x += 0.05, t += 0.1) m.update({}, x, 0, 0, t);
  EXPECT_EQ(0u, m.size());
}
TEST(Memory, VisibleObstacleThatLeftIsForgotten) {
  ObstacleMemory m; double t = 10; int n = 0;
  for (int i = 0; i < 15; ++i, t += 0.1) m.update({{2.5, 0, 1.0}}, 0, 0, 0, t);
  for (int i = 0; i < 3; ++i, t += 0.1) m.update({}, 0, 0, 0, t);
  m.hidden(0, 0, [&](float, float, float) { ++n; }); EXPECT_EQ(1, n);
  for (int i = 0; i < 4; ++i, t += 0.1) m.update({}, 0, 0, 0, t);
  EXPECT_EQ(0u, m.size());
  m.update({{2.5, 0, 1.0}}, 0, 0, 0, t); n = 0; m.update({}, 0, 0, 0, t + 0.1);
  m.hidden(0, 0, [&](float, float, float) { ++n; }); EXPECT_EQ(0, n);  // one hit = noise
}
TEST(Memory, PersonLeavesNoGhost) {
  // Stands 5 s beside the robot, then leaves through the area that is not visible.
  ObstacleMemory m; double t = 10; int n = 0;
  const auto count = [&]() { n = 0; m.hidden(0, 0, [&](float, float, float) { ++n; }); return n; };
  for (int i = 0; i < 50; ++i, t += 0.1) m.update({{0.9f, 0.5f, 0.3f}}, 0, 0, 0, t);
  for (int i = 0; i < 10; ++i, t += 0.1) m.update({}, 0, 0, 0, t);
  EXPECT_EQ(1, count());
  for (int i = 0; i < 35; ++i, t += 0.1) m.update({}, 0, 0, 0, t);
  EXPECT_EQ(0, count());
  // Walks past at 1 m/s: never remembered.
  for (int i = 0; i < 30; ++i, t += 0.1) {
    m.update({{-1.5f + 0.1f*i, 0.9f, 0.3f}, {-1.48f + 0.1f*i, 0.9f, 0.3f}}, 0, 0, 0, t);
    EXPECT_EQ(0, count());
  }
}
TEST(Memory, ObjectIsNotForgottenWhileDrivingPastIt) {
  // Hidden for 7 s at 0.3 m/s, then the robot stops: forgotten after about 5 s.
  ObstacleMemory m; double t = 10, x = 0; int n = 0;
  const auto count = [&]() { n = 0; m.hidden(x, 0, [&](float, float, float) { ++n; }); return n; };
  for (int i = 0; i < 20; ++i, t += 0.1) m.update({{1.2f, 0.9f, 0.3f}}, 0, 0, 0, t);
  for (int i = 0; i < 70; ++i, t += 0.1, x += 0.03) { m.update({}, x, 0, 0, t); EXPECT_EQ(1, count()); }
  for (int i = 0; i < 30; ++i, t += 0.1) m.update({}, x, 0, 0, t);
  EXPECT_EQ(1, count());
  for (int i = 0; i < 30; ++i, t += 0.1) m.update({}, x, 0, 0, t);
  EXPECT_EQ(0, count());
}
TEST(Memory, NothingIsRememberedUnderTheRobot) {
  ObstacleMemory m; double t = 10; int n = 0;
  for (int i = 0; i < 20; ++i, t += 0.1) m.update({{1.0f, 0, 0.2f}}, 0, 0, 0, t);
  m.update({}, 0.5, 0, 0, t);
  m.hidden(0.5, 0, [&](float, float, float) { ++n; }); EXPECT_EQ(0, n);
}
TEST(Obstacles, StrayReturnsAreDropped) {
  std::vector<Point2> o{{1, 1}, {-2, 0.5}, {-2.05f, 0.5f}, {3, 0}, {3, 0.05f}, {3.05f, 0}};
  dropSparse(o, 3);
  ASSERT_EQ(3u, o.size());
  for (const auto& p : o) EXPECT_GT(p.x, 2.9);
}
// FootprintPlanner as localPlanner uses it in final_3D.launch.
class Planner : public testing::Test {
 protected:
  void SetUp() override {
    std::ifstream in(std::string(PATH_FOLDER) + "/pathList.ply");
    std::string line;
    while (std::getline(in, line) && line.find("end_header") == std::string::npos) {}
    double x, y, z; int id, g;
    while (in >> x >> y >> z >> id >> g) { group_[id] = g; end_[id] = 2*std::atan2(y, x)*180/M_PI; }
    planner.library.load(library(), 1.0);
    planner.footprint = Footprint::centered(kL, kW, 0);
    planner.rollout_margin = 0; planner.clearance_weight = 0.9; planner.preferred_clearance = 0.6;
    planner.follower.max_speed = 1.0; planner.follower.max_yaw_rate = 0.8; planner.follower.arc_angle = 1.0;
    planner.direct_angle = 20*M_PI/180; planner.direct_turn = 1.5;
  }
  FootprintPlanner::Result plan(double goal_deg, const std::vector<Point2>& obstacles = {}, bool ok = true) {
    planner.setObstacles(obstacles, 1.25);
    FootprintPlanner::Query q;
    q.scale = 1.25; q.range = 7; q.goal_distance = 10; q.v = q.w = 0;
    q.blocked = blocked_.data(); q.blocked_limit = 2; q.group_of = group_;
    q.direction_ok = [=](int r) { return std::fabs(wrapAngle((goal_deg - 10.0*r + 180)*M_PI/180)) <= M_PI/2; };
    q.score = [=](int r, int id) {
      const double d = std::fabs(wrapAngle((goal_deg - end_[id] - 10.0*r + 180)*M_PI/180))*180/M_PI;
      const double w = r < 18 ? std::fabs(std::fabs(r - 9.0) + 1) : std::fabs(std::fabs(r - 27.0) + 1);
      return (1 - std::sqrt(std::sqrt(0.02*d)))*w*w*w*w; };
    q.goal_direction = goal_deg*M_PI/180; q.direct_ok = [=]() { return ok; };
    return planner.plan(q, valid_);
  }
  FootprintPlanner planner;
 private:
  int group_[343]; double end_[343];
  std::vector<int> blocked_ = std::vector<int>(36*343, 0);
  std::vector<char> valid_ = std::vector<char>(36*343);
};
TEST_F(Planner, GoesStraightToANearlyAlignedGoalInTheOpen) {
  for (double goal : {-19.0, -7.0, 0.0, 3.0, 12.0}) {
    const auto r = plan(goal);
    ASSERT_TRUE(r.direct) << goal; ASSERT_GT(r.path.size(), 90u);
    EXPECT_NEAR(1.25, std::hypot(r.path.back().x, r.path.back().y), 0.03);
    const double look = std::atan2(r.path[64].y, r.path[64].x)*180/M_PI;
    EXPECT_LE(std::fabs(look), std::fabs(goal)); EXPECT_GE(look*goal, 0);  // towards it, never beyond
    EXPECT_GE(r.group, 0); EXPECT_EQ(18 + std::lround(goal/10), r.rotation);
  }
}
TEST_F(Planner, GoesStraightBackwardsAsWell) {
  const auto r = plan(172);
  ASSERT_TRUE(r.direct);
  EXPECT_LT(r.path.back().x, -1.2); EXPECT_GT(r.path.back().y, 0);
  EXPECT_LT(r.path.back().yaw, 0); EXPECT_GT(r.path.back().yaw, -8.1*M_PI/180);  // the body stays nearly aligned
  planner.two_way = false;
  EXPECT_FALSE(plan(172).direct);
}
TEST_F(Planner, LeavesTurnsAndObstaclesToTheLibrary) {
  EXPECT_FALSE(plan(25).direct);
  EXPECT_FALSE(plan(5, {}, false).direct);
  // half width 0.69 + preferred clearance 0.60
  EXPECT_TRUE(plan(0, {{2.5, 1.45}}).direct);
  EXPECT_FALSE(plan(0, {{2.5, 1.15}}).direct);
  EXPECT_FALSE(plan(0, {{4.2, 0}}).direct);
  const auto around = plan(0, {{2.5, 0}, {2.5, 0.1f}, {2.5, -0.1f}});
  ASSERT_GE(around.group, 0); EXPECT_FALSE(around.direct);
  planner.direct_angle = 0;
  EXPECT_FALSE(plan(0).direct);
}
TEST_F(Planner, StraightPathIsTheSameWithAnObstacleOutOfReach) {
  const auto a = plan(8), b = plan(8, {{-3, 3}});
  ASSERT_TRUE(a.direct && b.direct); ASSERT_EQ(a.path.size(), b.path.size());
  for (size_t i = 0; i < a.path.size(); ++i) { EXPECT_EQ(a.path[i].x, b.path[i].x); EXPECT_EQ(a.path[i].y, b.path[i].y); }
}
// A person walking towards the robot, 0.1 m left of its lane: every path keeps
// a score, and the one chosen leads away on the free side early.
TEST_F(Planner, DodgesSomebodyWalkingTowardsTheRobot) {
  for (const double side : {-0.1, 0.1}) {
    planner.mover_side = 0;
    planner.movers = {{11, side, -1.4, 0, 0.3, 1}};
    const auto r = plan(0);
    ASSERT_GE(r.group, 0);
    EXPECT_LT(r.path.back().y*side, 0) << side;
    EXPECT_GT(std::fabs(r.path.back().y), 0.15) << side;
  }
}
TEST_F(Planner, KeepsTheSideOnceChosen) {
  planner.mover_side = 0.5;   // was going left, now the right would be a little better
  planner.movers = {{8, 0.05, -1.2, 0, 0.3, 1}};
  EXPECT_GT(plan(0).path.back().y, 0.15);
}
TEST_F(Planner, PassesBehindSomebodyCrossing) {
  planner.movers = {{5, -4.5, 0, 1.0, 0.3, 1}};   // from the right, meets the robot after 5 s
  const auto r = plan(0);
  ASSERT_GE(r.group, 0);
  EXPECT_LT(r.path.back().y, 0.05);               // not to the left, where the person is going
}
TEST_F(Planner, MovingObstaclesNeverTakeAwayTheLastPath) {
  std::mt19937 rng(8);
  std::uniform_real_distribution<double> p(-3, 3), v(-1.5, 1.5);
  for (int i = 0; i < 60; ++i) {
    planner.movers.clear();
    for (int k = 0; k < 6; ++k) planner.movers.push_back({p(rng), p(rng), v(rng), v(rng), 0.4, k});
    EXPECT_GE(plan(0).group, 0) << i;
  }
}
TEST_F(Planner, SomebodyWhoIsNoDangerChangesNothing) {
  const auto alone = plan(0);
  for (const MovingObstacle o : {MovingObstacle{-3, 0, 1.4, 0, 0.3, 1}, {4, 3, 0, 1.0, 0.3, 1}, {4, 0, 1.4, 0, 0.3, 1}, {0.3, 2.2, 0.8, 0, 0.3, 1}}) {
    planner.movers = {o};
    const auto r = plan(0);
    EXPECT_EQ(alone.direct, r.direct) << o.x;
    EXPECT_NEAR(alone.path.back().y, r.path.back().y, 1e-6) << o.x;
  }
  // Beside the robot at 0.6 m: a little away from them, and still ahead.
  planner.movers = {{0.3, 1.6, 0.8, 0, 0.3, 1}};
  const auto r = plan(0);
  ASSERT_GE(r.group, 0);
  EXPECT_LE(r.path.back().y, 0); EXPECT_GT(r.path.back().x, 0.8);
}

int main(int argc, char** argv) { testing::InitGoogleTest(&argc, argv); return RUN_ALL_TESTS(); }
