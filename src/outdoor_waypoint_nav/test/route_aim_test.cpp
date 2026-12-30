#include <gtest/gtest.h>
#include <outdoor_waypoint_nav/route_aim.h>
using outdoor_waypoint_nav::RouteAim;
using outdoor_waypoint_nav::RoutePoint;
using outdoor_waypoint_nav::routeDistance;
namespace
{
double direction(const RoutePoint& from, const RoutePoint& to)
{
    return std::atan2(to.y - from.y, to.x - from.x) * 180.0 / M_PI;
}
RouteAim make(double preview)
{
    RouteAim aim;
    aim.preview = preview;
    return aim;
}
struct Drive
{
    double largest_step = 0.0;  // deg, change of the target direction in 0.1 s
    double closest = 1e9;       // m, to the way point of the corner
    double nearest_aim = 1e9;   // m, from the robot
    double turned = 0.0;        // deg
};
// A robot that turns towards the aim with at most 0.4 rad/s and drives 1 m/s.
// preview 0: sent from way point to way point, without this class.
Drive drive(double corner_deg, double preview, double radius, double leg = 15.0)
{
    const double a = corner_deg * M_PI / 180.0;
    const std::vector<RoutePoint> all{{0, 0}, {leg, 0}, {leg + (leg * std::cos(a)), leg * std::sin(a)}};
    RouteAim aim = make(preview);
    if(preview == 0.0)
    {
        aim.speed = 1e9;
    }
    RoutePoint robot{0, 0};
    double yaw = 0.0, last = 0.0;
    Drive result;
    std::size_t current = 1;
    for(int i = 0; i < 1000 && current < all.size(); ++i)
    {
        const RoutePoint target = aim.update({all.begin() + current - 1, all.end()}, robot, 0.1);
        const double heading = direction(robot, target);
        if(routeDistance(target, all[2]) > 0.01 || routeDistance(robot, target) > 2.0)
        {
            result.largest_step = std::max(result.largest_step, std::fabs(std::remainder(heading - last, 360.0)));
            result.nearest_aim = std::min(result.nearest_aim, routeDistance(robot, target));
        }
        last = heading;
        const double error = std::remainder((heading * M_PI / 180.0) - yaw, 2 * M_PI);
        const double turn = std::max(-0.04, std::min(0.04, 0.2 * error));
        yaw += turn;
        result.turned += std::fabs(turn) * 180.0 / M_PI;
        robot.x += 0.1 * std::cos(yaw);
        robot.y += 0.1 * std::sin(yaw);
        result.closest = std::min(result.closest, routeDistance(robot, all[1]));
        if(routeDistance(robot, all[current]) < radius)
        {
            ++current;
        }
    }
    EXPECT_EQ(all.size(), current) << corner_deg;
    return result;
}
}  // namespace

TEST(RouteAim, IsTheWaypointWhileItIsFar)
{
    RouteAim aim = make(6.0);
    const RoutePoint p = aim.update({{0, 0}, {20, 0}, {20, 20}}, {5, 1}, 0.1);
    EXPECT_DOUBLE_EQ(20.0, p.x);
    EXPECT_DOUBLE_EQ(0.0, p.y);
}
TEST(RouteAim, MovesOnAlongTheNextLegNearTheWaypoint)
{
    const RouteAim aim = make(6.0);
    const RoutePoint p = aim.target({{0, 0}, {20, 0}, {20, 20}}, {16, 0});
    EXPECT_NEAR(20.0, p.x, 1e-9);
    EXPECT_NEAR(2.0, p.y, 1e-6);
}
TEST(RouteAim, FollowsShortLegsAndEndsAtTheLastWaypoint)
{
    const RouteAim aim = make(6.0);
    const RoutePoint p = aim.target({{0, 0}, {3, 0}, {4, 0}, {4, 1}, {10, 1}}, {0, 0});
    EXPECT_NEAR(5.0, p.x, 1e-6);
    EXPECT_NEAR(1.0, p.y, 1e-6);
    const RoutePoint end = aim.target({{0, 0}, {3, 0}, {4, 0}}, {0.5, 0});
    EXPECT_NEAR(4.0, end.x, 1e-9);
    const RoutePoint last = aim.target({{0, 0}, {3, 0}}, {2.9, 0});
    EXPECT_NEAR(3.0, last.x, 1e-9);
}
TEST(RouteAim, RepeatedWaypointsAreHarmless)
{
    const RouteAim aim = make(6.0);
    const RoutePoint p = aim.target({{3, 0}, {3, 0}, {3, 0}, {13, 0}}, {0, 0});
    EXPECT_NEAR(6.0, p.x, 1e-6);
    EXPECT_NEAR(0.0, p.y, 1e-9);
}
TEST(RouteAim, TurnsGraduallyAndStillEntersTheArrivalRadius)
{
    for(double corner : {-95.0, -60.0, -20.0, 0.0, 30.0, 66.0, 79.0, 92.0})
    {
        const Drive with = drive(corner, 6.0, 3.0), without = drive(corner, 0.0, 3.0);
        EXPECT_LT(with.largest_step, 8.0) << corner;
        EXPECT_LT(with.closest, 2.9) << corner;
        EXPECT_GT(with.nearest_aim, 1.9) << corner;
        EXPECT_LE(with.turned, without.turned + 1.0) << corner;
        if(std::fabs(corner) > 50)
        {
            EXPECT_GT(without.largest_step, 45.0) << corner;
        }
    }
}
TEST(RouteAim, ScalesWithASmallArrivalRadius)
{
    for(double corner : {45.0, 90.0})
    {
        EXPECT_LT(drive(corner, 3.0, 1.5).closest, 1.5) << corner;
    }
}
TEST(RouteAim, SharpCornersKeepTheOldBehaviour)
{
    for(double corner : {110.0, 150.0, 180.0})
    {
        const double a = corner * M_PI / 180.0;
        const std::vector<RoutePoint> route{{0, 0}, {15, 0}, {15 + (15 * std::cos(a)), 15 * std::sin(a)}};
        RouteAim aim = make(6.0);
        const RoutePoint robot{12.1, 0};
        const RoutePoint before = aim.update(route, robot, 0.1);
        EXPECT_NEAR(15.0, before.x, 1e-9) << corner;
        const RoutePoint after = aim.update({route[1], route[2]}, robot, 0.1);
        EXPECT_NEAR(route[2].x, after.x, 1e-9) << corner;
        EXPECT_NEAR(route[2].y, after.y, 1e-9) << corner;
    }
}
TEST(RouteAim, ReachesTheNextWaypointEvenWhenTheRobotStands)
{
    RouteAim aim = make(6.0);
    const std::vector<RoutePoint> route{{0, 0}, {15, 0}, {15, 20}};
    const RoutePoint robot{12.5, 0};
    aim.update(route, robot, 0.1);
    RoutePoint p{0, 0};
    for(int i = 0; i < 80; ++i)
    {
        p = aim.update({route[1], route[2]}, robot, 0.1);
    }
    EXPECT_NEAR(20.0, p.y, 1e-9);
}
TEST(RouteAim, ResetStartsAtTheNewTarget)
{
    RouteAim aim = make(6.0);
    aim.update({{0, 0}, {15, 0}}, {0, 0}, 0.1);
    aim.reset();
    const RoutePoint p = aim.update({{0, 0}, {-15, 3}}, {0, 0}, 0.1);
    EXPECT_NEAR(-15.0, p.x, 1e-9);
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
