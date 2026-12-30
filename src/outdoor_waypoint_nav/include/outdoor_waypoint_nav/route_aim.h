#pragma once
// Point the robot steers at while it follows a route with corners. Far from the
// way point this is the way point itself. Closer than `preview` it moves on along
// the next legs, and once the way point is reached it runs to the next one with
// `speed`. The robot thus turns gradually instead of being sent to a target far
// aside at once. Corners sharper than `max_turn` are left alone: there the robot
// changes between forward and reverse, which needs less turning. Goals, arrival
// radii and obstacle avoidance do not change.
#include <algorithm>
#include <cmath>
#include <vector>

namespace outdoor_waypoint_nav
{
struct RoutePoint
{
    double x, y;
};

inline double routeDistance(const RoutePoint& a, const RoutePoint& b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

class RouteAim
{
public:
    double preview = 0.0;       // m
    double speed = 3.0;         // m/s
    double min_distance = 2.0;  // m, sharp corners never pull the aim closer than this
    double max_turn = 1.75;     // rad

    // route: the way point before the current one (or where the robot started),
    // the current one and the ones after it. dt: s since the last call.
    RoutePoint update(const std::vector<RoutePoint>& route, const RoutePoint& robot, double dt)
    {
        const RoutePoint wanted = target(route, robot);
        if(active_ && routeDistance(route[1], current_) > 0.01 && sharp(before_, route[0], route[1]))
        {
            active_ = false;  // on to the next way point
        }
        before_ = route[0];
        current_ = route[1];
        const double left = routeDistance(aim_, wanted);
        const double step = speed * std::max(0.0, dt);
        if(!active_ || left <= step)
        {
            aim_ = wanted;
        }
        else
        {
            aim_.x += (wanted.x - aim_.x) * step / left;
            aim_.y += (wanted.y - aim_.y) * step / left;
        }
        // The next way point lies behind the robot, or the route ends here.
        if(routeDistance(aim_, robot) < min_distance)
        {
            aim_ = wanted;
        }
        active_ = true;
        return aim_;
    }

    void reset()
    {
        active_ = false;
    }

    RoutePoint target(const std::vector<RoutePoint>& route, const RoutePoint& robot) const
    {
        RoutePoint point = route[1];
        double rest = preview - routeDistance(robot, point);
        for(std::size_t i = 2; i < route.size() && rest > 0.0; ++i)
        {
            if(sharp(route[i - 2], route[i - 1], route[i]))
            {
                return point;
            }
            const RoutePoint from = route[i - 1];
            const double length = routeDistance(from, route[i]);
            const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.1)));
            for(int k = 1; k <= steps && rest > 0.0; ++k)
            {
                const double t = std::min(static_cast<double>(k) / steps,
                                          length > 0.0 ? (static_cast<double>(k - 1) / steps) + (rest / length) : 1.0);
                const RoutePoint next{from.x + ((route[i].x - from.x) * t), from.y + ((route[i].y - from.y) * t)};
                const double distance = routeDistance(next, robot);
                if(distance < min_distance && distance < routeDistance(point, robot))
                {
                    return point;
                }
                rest -= length / steps;
                point = next;
            }
        }
        return point;
    }

private:
    bool sharp(const RoutePoint& a, const RoutePoint& b, const RoutePoint& c) const
    {
        const double in_x = b.x - a.x, in_y = b.y - a.y, out_x = c.x - b.x, out_y = c.y - b.y;
        return std::fabs(std::atan2((in_x * out_y) - (in_y * out_x), (in_x * out_x) + (in_y * out_y))) > max_turn;
    }

    RoutePoint aim_{0.0, 0.0}, before_{0.0, 0.0}, current_{0.0, 0.0};
    bool active_ = false;
};
}  // namespace outdoor_waypoint_nav
