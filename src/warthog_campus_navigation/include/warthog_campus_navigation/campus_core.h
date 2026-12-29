#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace warthog_campus_navigation {
constexpr double kPi = 3.14159265358979323846;
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double clamp(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }
struct Point { double x=0, y=0, z=0, h=0; };
struct Pose { double x=0, y=0, yaw=0; };
struct Cell {
  double ground=std::numeric_limits<double>::infinity(), height=0;
  double gx=0, gy=0, roughness=0;
  int count=0;
  bool fitted=false;
};
struct Config {
  double resolution=0.15, range=6.0;
  double length=1.52, width=1.38, padding=0.06;
  double obstacle_height=0.15, ground_height=0.10;
  double max_slope=25*kPi/180, max_cross_slope=20*kPi/180;
  double max_roughness=0.10, max_step=0.20;
  double fit_radius=0.45;
  bool require_ground=false;  // Campus defaults noDataObstacle=false; configurable.
  double ground_check_start=1.1;
};
class TerrainGrid {
 public:
  explicit TerrainGrid(const Config& config);
  void build(const std::vector<Point>& points);
  const Cell* at(double x, double y) const;
  const Cell& cell(int x, int y) const;
  double center(int i) const;
  int size() const { return size_; }
  const Config& config() const { return cfg_; }
  bool footprintSafe(const Pose& pose, double* cost=nullptr) const;
  bool rotationSafe(double target_yaw) const;
  unsigned char cost(const Cell& cell) const;
 private:
  Config cfg_;
  int size_;
  std::vector<Cell> cells_;
};
struct Primitive {
  int id=0, group=0;
  std::vector<Point> points;
  std::vector<double> radii,tangents;
  bool monotonic_radius=true;
};
std::vector<Primitive> loadPrimitives(const std::string& file);
struct SearchConfig {
  double path_scale=1.25, min_path_scale=0.75, scale_step=0.25;
  double adjacent_range=4.25, min_path_range=1.0, path_range_step=0.5;
  double direction_threshold=90*kPi/180, sample_step=0.10;
  double lookahead=0.8, start_length=1.0;
  bool two_way=true;
  int max_candidates=2048;
};
struct Selection {
  bool valid=false, reverse=false;
  int primitive=-1, group=-1, rotation=0;
  double scale=1.0, range=0;
  double score=std::numeric_limits<double>::infinity();
  // Only the group's common first segment is sent to the follower. The full
  // continuation is collision checked and retained in odom for hysteresis.
  std::vector<Pose> path;
  std::vector<Pose> continuation;
};
Selection evaluatePath(const Selection& candidate, const TerrainGrid& grid,
                       const Point& goal, const std::vector<Point>& global_path,
                       const SearchConfig& config,
                       double previous_direction=std::numeric_limits<double>::quiet_NaN());
Selection selectPath(const std::vector<Primitive>& primitives, const TerrainGrid& grid,
                     const Point& goal, const std::vector<Point>& global_path,
                     const SearchConfig& config,
                     double previous_direction=std::numeric_limits<double>::quiet_NaN());
}  // namespace warthog_campus_navigation
