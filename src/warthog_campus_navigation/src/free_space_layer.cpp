// Keeps a costmap completely free (white). A costmap without any layer is never
// published, and move_base needs both of its costmaps to exist. No sensor data
// is projected to 2D, so neither costmap can block or stop the robot.
#include <costmap_2d/layer.h>
#include <costmap_2d/layered_costmap.h>
#include <pluginlib/class_list_macros.h>
#include <algorithm>

namespace warthog_campus_navigation {
class FreeSpaceLayer : public costmap_2d::Layer {
 public:
  void onInitialize() override {enabled_=true;current_=true;}
  void updateBounds(double,double,double,double* min_x,double* min_y,double* max_x,double* max_y) override {
    const auto* map=layered_costmap_->getCostmap();
    *min_x=std::min(*min_x,map->getOriginX());*min_y=std::min(*min_y,map->getOriginY());
    *max_x=std::max(*max_x,map->getOriginX()+map->getSizeInMetersX());
    *max_y=std::max(*max_y,map->getOriginY()+map->getSizeInMetersY());
  }
  // LayeredCostmap has just reset this area to its default value, FREE_SPACE.
  void updateCosts(costmap_2d::Costmap2D&,int,int,int,int) override {}
};
}  // namespace warthog_campus_navigation
PLUGINLIB_EXPORT_CLASS(warthog_campus_navigation::FreeSpaceLayer,costmap_2d::Layer)
