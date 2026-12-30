#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace warthog_campus_navigation {
// Local ground gradient on the planar voxel grid of the terrain analysis nodes.
// Removing it before computing the elevation above ground keeps an inclined
// road from being reported as an obstacle. The gradient is the median slope
// between lowest points of cells, so a step or an isolated obstacle does not
// tilt it, and it is limited: steeper faces keep their elevation.
class GroundSlope {
 public:
  // window: half size of the square window; [min_step, max_step]: pair baseline.
  // All in cells.
  GroundSlope(int width, float cell_size, int window, int min_step, int max_step)
      : width_(width), window_(window), min_step_(min_step), max_step_(max_step),
        size_(cell_size), low_(width*width), valid_(width*width),
        gx_(width*width), gy_(width*width) {}
  void reset() {
    std::fill(valid_.begin(), valid_.end(), 0);
    std::fill(gx_.begin(), gx_.end(), 0.0f);
    std::fill(gy_.begin(), gy_.end(), 0.0f);
  }
  // dx, dy: point position relative to the center of the grid.
  void add(float dx, float dy, float z) {
    const int x = index(dx), y = index(dy);
    if (x < 0 || y < 0 || x >= width_ || y >= width_) return;
    const int i = width_*x + y;
    if (!valid_[i] || z < low_[i]) { low_[i] = z; valid_[i] = 1; }
  }
  void estimate(double max_slope_deg) {
    const float limit = std::tan(max_slope_deg*3.14159265358979/180.0);
    for (int x = 0; x < width_; ++x) for (int y = 0; y < width_; ++y) {
      const int i = width_*x + y;
      if (!valid_[i]) continue;
      const float gx = medianSlope(x, y, 1, 0), gy = medianSlope(x, y, 0, 1);
      const float norm = std::sqrt(gx*gx + gy*gy);
      const float scale = norm > limit ? limit/norm : 1.0f;
      gx_[i] = gx*scale; gy_[i] = gy*scale;
    }
  }
  // Height gained by the ground from the center of cell (x, y) to the point.
  float offset(float dx, float dy, int x, int y) const {
    const int i = width_*x + y, half = width_/2;
    return gx_[i]*(dx - size_*(x - half)) + gy_[i]*(dy - size_*(y - half));
  }
 private:
  int index(float d) const { return static_cast<int>(std::floor(d/size_ + 0.5f)) + width_/2; }
  float medianSlope(int cx, int cy, int ax, int ay) {
    slopes_.clear();
    const int x1 = std::min(width_-1, cx+window_), y1 = std::min(width_-1, cy+window_);
    for (int x = std::max(0, cx-window_); x <= x1; ++x)
      for (int y = std::max(0, cy-window_); y <= y1; ++y) {
        const int i = width_*x + y;
        if (!valid_[i]) continue;
        for (int step = min_step_; step <= max_step_; ++step) {
          const int x2 = x + ax*step, y2 = y + ay*step;
          if (x2 > x1 || y2 > y1) break;
          const int j = width_*x2 + y2;
          if (valid_[j]) slopes_.push_back((low_[j] - low_[i])/(step*size_));
        }
      }
    if (slopes_.size() < 10) return 0;  // too little ground: no compensation
    std::nth_element(slopes_.begin(), slopes_.begin() + slopes_.size()/2, slopes_.end());
    return slopes_[slopes_.size()/2];
  }
  int width_, window_, min_step_, max_step_;
  float size_;
  std::vector<float> low_;
  std::vector<char> valid_;
  std::vector<float> gx_, gy_, slopes_;
};
// Elevation tolerance for roll/pitch error, growing with distance.
inline float removeDistanceNoise(float elevation, float distance, double ratio, double start) {
  if (ratio <= 0 || distance <= start) return elevation;
  return std::max(0.0f, elevation - static_cast<float>(ratio*(distance - start)));
}
}  // namespace warthog_campus_navigation
