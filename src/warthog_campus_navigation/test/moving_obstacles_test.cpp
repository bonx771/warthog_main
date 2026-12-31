#include <gtest/gtest.h>
#include <warthog_campus_navigation/system_planner/moving_obstacles.h>
#include <random>
using namespace local_planner;
namespace {
const Footprint kBody = Footprint::centered(1.52, 1.38, 0);
struct Box { double x0, y0, x1, y1, height; };
Box box(double x, double y, double sx, double sy, double h = 1.7) { return {x - sx/2, y - sy/2, x + sx/2, y + sy/2, h}; }

// RS-Helios like scan of boxes on ground z = slope*x, LiDAR 1.23 m above it.
std::vector<ScanPoint> scan(const std::vector<Box>& boxes, double sx, double sy, double slope, std::mt19937& rng) {
  std::normal_distribution<double> noise(0, 0.015);
  std::vector<ScanPoint> out;
  const double sz = 1.23 + slope*sx;
  for (int ring = 0; ring < 24; ++ring) {
    const double tilt = std::tan((-25 + 37.0*ring/23)*M_PI/180);
    for (int i = 0; i < 900; ++i) {
      const double a = i*0.4*M_PI/180, c = std::cos(a), s = std::sin(a);
      const double down = tilt - slope*c;
      double best = down < 0 ? -1.23/down : 1e9;
      for (const auto& b : boxes) {
        const double tx0 = (b.x0 - sx)/c, tx1 = (b.x1 - sx)/c, ty0 = (b.y0 - sy)/s, ty1 = (b.y1 - sy)/s;
        const double t0 = std::max(std::min(tx0, tx1), std::min(ty0, ty1)), t1 = std::min(std::max(tx0, tx1), std::max(ty0, ty1));
        if (t0 > 0 && t0 <= t1 && sz + t0*tilt < b.height + slope*(sx + t0*c)) best = std::min(best, t0);
      }
      if (best > 40 || best < 1.2) continue;
      best += noise(rng);
      out.push_back({float(sx + best*c), float(sy + best*s), float(sz + best*tilt)});
    }
  }
  return out;
}
struct Result { int frames = 0, detected = 0; double first = -1; MovingObstacle last{0, 0, 0, 0, 0, -1}; };
template <typename F> Result drive(F boxes, double vx, double wy, double slope = 0, double seconds = 6) {
  MovingObstacleTracker tracker; std::mt19937 rng(3); Result r;
  for (int i = 0; i*0.05 < seconds; ++i) {
    const double t = i*0.05, x = vx*t, y = wy*t;
    tracker.update(scan(boxes(t), x, y, slope, rng), x, y, 1.23 + slope*x, 100 + t);
    ++r.frames;
    const auto found = tracker.moving();
    if (!found.empty()) { ++r.detected; if (r.first < 0) r.first = t; r.last = found.front(); }
  }
  return r;
}
std::vector<Pose2> ahead(double length = 1.25, bool reverse = false) {
  std::vector<Pose2> p;
  for (double x = 0; x <= length + 1e-9; x += 0.05) p.push_back({reverse ? -x : x, 0, 0});
  return p;
}
MovingLimit limit(const std::vector<MovingObstacle>& o, double v = 1.0, double floor = 0.3) {
  return movingSpeedLimit(ahead(), false, v, 0, o, kBody, 1.0, floor, 3.0);
}
}  // namespace

TEST(Tracker, MeasuresAPersonCrossingFarAway) {
  const Result r = drive([](double t) { return std::vector<Box>{box(9, -4 + 1.4*t, 0.5, 0.4)}; }, 1.0, 0, 0, 4);
  EXPECT_LT(r.first, 0.8);
  EXPECT_GT(r.detected, 60);
  EXPECT_NEAR(0, r.last.vx, 0.2);
  EXPECT_NEAR(1.4, r.last.vy, 0.2);
  EXPECT_NEAR(-4 + 1.4*3.95, r.last.y, 0.25);
}
TEST(Tracker, MeasuresSomeoneComingTowardsTheRobot) {
  const Result r = drive([](double t) { return std::vector<Box>{box(11.5 - 1.2*t, 0.2, 0.4, 0.5)}; }, 1.0, 0, 0, 3.5);
  EXPECT_LT(r.first, 0.9);
  EXPECT_NEAR(-1.2, r.last.vx, 0.2);
}
TEST(Tracker, StaticSceneSeenWhileDrivingIsNotMoving) {
  // Posts, a car sized block, a wall, and a wall seen between two posts.
  const auto scene = [](double) { return std::vector<Box>{box(6, 2, 0.3, 0.3), box(8, 2.8, 0.3, 0.3), box(7, -2.5, 0.5, 0.5),
      box(9, -3, 2.0, 1.0), box(6, 6, 12, 0.3, 2.5), box(4, 3, 0.4, 0.4), box(3, -2, 0.6, 0.2)}; };
  EXPECT_EQ(0, drive(scene, 1.0, 0).detected);
  EXPECT_EQ(0, drive(scene, -1.0, 0).detected);
  EXPECT_EQ(0, drive(scene, 0.8, 0.2, 0.12).detected);
}
TEST(Tracker, BareSlopeIsNotMoving) {
  EXPECT_EQ(0, drive([](double) { return std::vector<Box>{}; }, 1.0, 0, 0.14).detected);
}
TEST(Tracker, StandingPersonIsForgottenAsMoving) {
  const Result r = drive([](double t) { return std::vector<Box>{box(6, -2 + 1.0*std::min(t, 2.0), 0.4, 0.5)}; }, 0, 0, 0, 6);
  EXPECT_GT(r.detected, 25);
  EXPECT_LT(r.detected, 60);   // 2 s of walking, gone within 1 s after it
}
TEST(MovingLimit, NothingMovingOrSwitchedOffKeepsFullSpeed) {
  EXPECT_DOUBLE_EQ(1.0, limit({}).speed);
  EXPECT_DOUBLE_EQ(1.0, limit({{3, 0, -1, 0, 0.3, 1}}, 1.0, 0.0).speed);
}
TEST(MovingLimit, NeverStopsTheRobot) {
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> p(-6, 6), s(-2, 2);
  for (int i = 0; i < 2000; ++i) {
    const auto m = limit({{p(rng), p(rng), s(rng), s(rng), 0.3, 1}, {p(rng), p(rng), s(rng), s(rng), 0.4, 2}}, std::fabs(s(rng))/2);
    ASSERT_GE(m.speed, 0.3); ASSERT_LE(m.speed, 1.0);
  }
}
TEST(MovingLimit, SlowsForAPersonWhoWillMeetTheRobot) {
  EXPECT_LT(limit({{4, -2.8, 0, 1.0, 0.3, 1}}).speed, 0.95);          // crossing, still beside the lane
  EXPECT_DOUBLE_EQ(0.3, limit({{4, 0, -1.4, 0, 0.3, 1}}).speed);      // head-on: no speed avoids it
}
TEST(MovingLimit, IgnoresWhoWillNotMeetTheRobot) {
  EXPECT_DOUBLE_EQ(1.0, limit({{4, -2, 0, -1.0, 0.3, 1}}).speed);     // walks away to the side
  EXPECT_DOUBLE_EQ(1.0, limit({{3, 0, 1.2, 0, 0.3, 1}}).speed);       // ahead and faster
  EXPECT_DOUBLE_EQ(1.0, limit({{0.5, 1.0, 1.0, 0, 0.3, 1}}).speed);   // walks beside the robot
  EXPECT_DOUBLE_EQ(1.0, limit({{-2, 0, 1.5, 0, 0.3, 1}}).speed);      // catches up from behind
  EXPECT_DOUBLE_EQ(1.0, limit({{8, -4, 0, 0.5, 0.3, 1}}).speed);      // too late to matter
}
TEST(MovingLimit, WorksInReverse) {
  const std::vector<MovingObstacle> behind{{-4, 0, 1.4, 0, 0.3, 1}}, front{{4, 0, -1.4, 0, 0.3, 1}};
  EXPECT_DOUBLE_EQ(0.3, movingSpeedLimit(ahead(1.25, true), true, -1, 0, behind, kBody, 1, 0.3, 3).speed);
  EXPECT_DOUBLE_EQ(1.0, movingSpeedLimit(ahead(1.25, true), true, -1, 0, front, kBody, 1, 0.3, 3).speed);
}

int main(int argc, char** argv) { testing::InitGoogleTest(&argc, argv); return RUN_ALL_TESTS(); }
