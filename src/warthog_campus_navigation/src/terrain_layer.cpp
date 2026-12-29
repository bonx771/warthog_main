#include <warthog_campus_navigation/ros_utils.h>
#include <costmap_2d/costmap_layer.h>
#include <pluginlib/class_list_macros.h>
#include <mutex>

namespace warthog_campus_navigation {
class TerrainLayer : public costmap_2d::CostmapLayer {
 public:
  void onInitialize() override {
    ros::NodeHandle nh("~/"+name_);
    cfg_=readConfig(nh);TerrainGrid validation(cfg_);
    nh.param("enabled",enabled_,true);nh.param("sensor_timeout",timeout_,0.7);
    std::string topic="/campus_3d/terrain_map_ext";nh.param("topic",topic,topic);
    default_value_=costmap_2d::NO_INFORMATION;
    matchSize();current_=false;
    subscriber_=nh.subscribe<sensor_msgs::PointCloud2>(topic,1,[this](const sensor_msgs::PointCloud2ConstPtr& msg){
      std::lock_guard<std::mutex> lock(mutex_);cloud_=msg;});
  }
  void updateBounds(double robot_x,double robot_y,double /*yaw*/,double* min_x,double* min_y,
                    double* max_x,double* max_y) override {
    if(!enabled_) {current_=true;return;}
    sensor_msgs::PointCloud2ConstPtr cloud;
    {std::lock_guard<std::mutex> lock(mutex_);cloud=cloud_;}
    current_=cloud&&fresh(cloud->header.stamp,timeout_);
    if(!current_) return;
    auto* master=layered_costmap_->getCostmap();
    if(layered_costmap_->isRolling()) updateOrigin(master->getOriginX(),master->getOriginY());
    try {
      auto points=cloudPoints(*cloud,*tf_,layered_costmap_->getGlobalFrameID());
      if(points.empty()) {current_=false;return;}
      for(auto& point:points) {point.x-=robot_x;point.y-=robot_y;}
      TerrainGrid grid(cfg_);grid.build(points);
      resetMaps();
      for(int y=0;y<grid.size();++y) for(int x=0;x<grid.size();++x) {
        const auto value=grid.cost(grid.cell(x,y));if(value==255) continue;
        unsigned int mx,my;
        if(worldToMap(robot_x+grid.center(x),robot_y+grid.center(y),mx,my)) {
          const auto old=getCost(mx,my);
          setCost(mx,my,old==costmap_2d::NO_INFORMATION?value:std::max(old,value));
        }
      }
      // Include both old and new bounds so disappearing people and moving
      // rolling-window edges are cleared by LayeredCostmap's master reset.
      if(have_bounds_) {
        *min_x=std::min(*min_x,last_min_x_);*min_y=std::min(*min_y,last_min_y_);
        *max_x=std::max(*max_x,last_max_x_);*max_y=std::max(*max_y,last_max_y_);
      }
      last_min_x_=robot_x-cfg_.range;last_min_y_=robot_y-cfg_.range;
      last_max_x_=robot_x+cfg_.range;last_max_y_=robot_y+cfg_.range;have_bounds_=true;
      *min_x=std::min(*min_x,last_min_x_);*min_y=std::min(*min_y,last_min_y_);
      *max_x=std::max(*max_x,last_max_x_);*max_y=std::max(*max_y,last_max_y_);
    } catch(const std::exception& e) {current_=false;ROS_WARN_THROTTLE(2.0,"TerrainLayer: %s",e.what());}
  }
  void updateCosts(costmap_2d::Costmap2D& master,int min_i,int min_j,int max_i,int max_j) override {
    if(enabled_&&current_) updateWithMax(master,min_i,min_j,max_i,max_j);
  }
  void reset() override {resetMaps();current_=false;}
 private:
  Config cfg_;ros::Subscriber subscriber_;sensor_msgs::PointCloud2ConstPtr cloud_;
  std::mutex mutex_;double timeout_=0.7;
  bool have_bounds_=false;
  double last_min_x_=0,last_min_y_=0,last_max_x_=0,last_max_y_=0;
};
}  // namespace warthog_campus_navigation
PLUGINLIB_EXPORT_CLASS(warthog_campus_navigation::TerrainLayer,costmap_2d::Layer)
