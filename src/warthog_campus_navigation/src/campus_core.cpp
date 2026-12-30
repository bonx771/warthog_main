#include <warthog_campus_navigation/campus_core.h>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace warthog_campus_navigation {
TerrainGrid::TerrainGrid(const Config& config) : cfg_(config) {
  if (!std::isfinite(cfg_.resolution) || cfg_.resolution < 0.05 ||
      !std::isfinite(cfg_.range) || cfg_.range < 1 || cfg_.range > 100 ||
      cfg_.length <= 0 || cfg_.width <= 0 || cfg_.padding < 0 ||
      cfg_.max_slope <= 0 || cfg_.max_cross_slope <= 0 || cfg_.max_roughness <= 0)
    throw std::invalid_argument("Invalid terrain grid or footprint configuration");
  size_ = 2*static_cast<int>(std::ceil(cfg_.range/cfg_.resolution))+1;
  if (size_ > 1001) throw std::invalid_argument("Terrain grid is too large");
  cells_.resize(size_*size_);
}
double TerrainGrid::center(int i) const { return (i-size_/2)*cfg_.resolution; }
const Cell& TerrainGrid::cell(int x, int y) const { return cells_[y*size_+x]; }
const Cell* TerrainGrid::at(double x, double y) const {
  const int ix=static_cast<int>(std::floor(x/cfg_.resolution+0.5))+size_/2;
  const int iy=static_cast<int>(std::floor(y/cfg_.resolution+0.5))+size_/2;
  return ix>=0 && iy>=0 && ix<size_ && iy<size_ ? &cell(ix,iy) : nullptr;
}
void TerrainGrid::build(const std::vector<Point>& points) {
  std::fill(cells_.begin(), cells_.end(), Cell());
  for (const auto& p: points) {
    if (!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||!std::isfinite(p.h)) continue;
    const int x=static_cast<int>(std::floor(p.x/cfg_.resolution+0.5))+size_/2;
    const int y=static_cast<int>(std::floor(p.y/cfg_.resolution+0.5))+size_/2;
    if (x<0||y<0||x>=size_||y>=size_) continue;
    Cell& c=cells_[y*size_+x];
    ++c.count;
    c.height=std::max(c.height, std::max(0.0,p.h));
    if (p.h<=cfg_.ground_height) c.ground=std::min(c.ground,p.z);
  }
  const int radius=std::max(1,static_cast<int>(std::ceil(cfg_.fit_radius/cfg_.resolution)));
  for (int y=0;y<size_;++y) for (int x=0;x<size_;++x) {
    Cell& c=cells_[y*size_+x];
    if (!c.count) continue;
    double sx=0,sy=0,sz=0,sxx=0,syy=0,sxy=0,sxz=0,syz=0,szz=0,n=0;
    for (int j=std::max(0,y-radius);j<=std::min(size_-1,y+radius);++j)
      for (int i=std::max(0,x-radius);i<=std::min(size_-1,x+radius);++i) {
        const Cell& neighbor=cell(i,j);
        if (!std::isfinite(neighbor.ground)) continue;
        double px=(i-x)*cfg_.resolution,py=(j-y)*cfg_.resolution,pz=neighbor.ground;
        sx+=px; sy+=py; sz+=pz; sxx+=px*px; syy+=py*py;
        sxy+=px*py; sxz+=px*pz; syz+=py*pz; szz+=pz*pz; ++n;
      }
    if(n<6) continue;
    double xx=sxx-sx*sx/n,yy=syy-sy*sy/n,xy=sxy-sx*sy/n;
    double xz=sxz-sx*sz/n,yz=syz-sy*sz/n,det=xx*yy-xy*xy;
    if(det<1e-9) continue;
    // A thin LiDAR ring arc (one or two rows of cells) does not constrain the
    // slope across it: centimetres of noise would become a steep false slope.
    // Such cells are still judged by their height above ground and step.
    const double spread=((xx+yy)/2-std::sqrt((xx-yy)*(xx-yy)/4+xy*xy))/n;
    const double min_spread=0.75*cfg_.resolution;
    if(spread<min_spread*min_spread) continue;
    c.gx=(xz*yy-yz*xy)/det; c.gy=(yz*xx-xz*xy)/det;
    const double variance=(szz-sz*sz/n-c.gx*xz-c.gy*yz)/n;
    c.roughness=std::sqrt(std::max(0.0,variance)); c.fitted=true;
    // Abrupt transitions between adjacent ground cells (not an overall ramp).
    if(std::isfinite(c.ground)) for(int j=std::max(0,y-1);j<=std::min(size_-1,y+1);++j)
      for(int i=std::max(0,x-1);i<=std::min(size_-1,x+1);++i)
        if(std::isfinite(cell(i,j).ground) && std::fabs(cell(i,j).ground-c.ground)>cfg_.max_step)
          c.height=std::max(c.height,cfg_.obstacle_height+0.01);
  }
}
unsigned char TerrainGrid::cost(const Cell& c) const {
  if (!c.count) return 255;
  const double slope=std::atan(std::hypot(c.gx,c.gy));
  if (c.height>cfg_.obstacle_height || (c.fitted &&
      (slope>cfg_.max_slope || c.roughness>cfg_.max_roughness))) return 254;
  double value=std::max(0.0,c.height-0.025)/std::max(0.01,cfg_.obstacle_height);
  if(c.fitted) value=std::max(value,0.6*slope/cfg_.max_slope+0.4*c.roughness/cfg_.max_roughness);
  return static_cast<unsigned char>(clamp(value*180,0,180));
}
bool TerrainGrid::footprintSafe(const Pose& pose, double* penalty) const {
  const double hl=cfg_.length/2+cfg_.padding,hw=cfg_.width/2+cfg_.padding;
  // Include the cell extent: the real point can be anywhere inside its cell.
  const double margin=cfg_.resolution*std::sqrt(0.5);
  const double r=std::hypot(hl,hw)+margin;
  int x0=std::max(0,static_cast<int>(std::floor((pose.x-r)/cfg_.resolution))+size_/2);
  int x1=std::min(size_-1,static_cast<int>(std::ceil((pose.x+r)/cfg_.resolution))+size_/2);
  int y0=std::max(0,static_cast<int>(std::floor((pose.y-r)/cfg_.resolution))+size_/2);
  int y1=std::min(size_-1,static_cast<int>(std::ceil((pose.y+r)/cfg_.resolution))+size_/2);
  if(std::fabs(pose.x)+r>cfg_.range || std::fabs(pose.y)+r>cfg_.range) return false;
  double worst=0;
  const double cs=std::cos(pose.yaw),sn=std::sin(pose.yaw);
  for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
    double dx=center(x)-pose.x,dy=center(y)-pose.y;
    if(std::fabs(cs*dx+sn*dy)>hl+margin || std::fabs(-sn*dx+cs*dy)>hw+margin) continue;
    const Cell& c=cell(x,y);
    unsigned char v=cost(c);
    if(v==254) return false;
    if(c.fitted && std::atan(std::fabs(-sn*c.gx+cs*c.gy))>cfg_.max_cross_slope) return false;
    if(v!=255) worst=std::max(worst,static_cast<double>(v)/180.0);
  }
  if(cfg_.require_ground && std::hypot(pose.x,pose.y)>cfg_.ground_check_start) {
    // Require measured support near all four wheel locations. A planar fit
    // alone does not turn unobserved cells into observed ground.
    for(double dx: {-cfg_.length*0.35,cfg_.length*0.35})
      for(double dy: {-cfg_.width*0.35,cfg_.width*0.35}) {
        bool known=false;
        for(double ox: {-cfg_.resolution,0.0,cfg_.resolution})
          for(double oy: {-cfg_.resolution,0.0,cfg_.resolution}) {
            const Cell* c=at(pose.x+cs*dx-sn*dy+ox,pose.y+sn*dx+cs*dy+oy);
            known=known || (c && std::isfinite(c->ground));
          }
        if(!known) return false;
      }
  }
  if(penalty) *penalty=worst;
  return true;
}
bool TerrainGrid::rotationSafe(double target_yaw) const {
  const int n=std::max(1,static_cast<int>(std::ceil(std::fabs(wrap(target_yaw))/0.05)));
  for(int i=0;i<=n;++i) if(!footprintSafe({0,0,wrap(target_yaw)*i/n})) return false;
  return true;
}
std::vector<Primitive> loadPrimitives(const std::string& file) {
  std::ifstream in(file);
  if(!in) throw std::runtime_error("Cannot read campus path library: "+file);
  std::string line; int vertices=-1; bool header=false,ascii=false;
  while(std::getline(in,line)) {
    std::istringstream row(line); std::string a,b; row>>a>>b;
    if(a=="format" && b=="ascii") ascii=true;
    if(a=="element" && b=="vertex") row>>vertices;
    if(a=="end_header") {header=true;break;}
  }
  if(!header||!ascii||vertices<1||vertices>1000000) throw std::runtime_error("Invalid campus PLY header");
  std::vector<Primitive> paths(343);
  for(int i=0;i<343;++i) paths[i].id=i;
  for(int i=0;i<vertices;++i) {
    Point p; int id,group;
    if(!(in>>p.x>>p.y>>p.z>>id>>group)||id<0||id>=343||group<0||group>=7||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))
      throw std::runtime_error("Invalid campus PLY vertex");
    paths[id].group=group; paths[id].points.push_back(p);
  }
  for(auto& path:paths) {
    if(path.points.size()<2) throw std::runtime_error("Incomplete campus path library");
    for(size_t i=0;i<path.points.size();++i) {
      const auto& p=path.points[i];
      const auto& a=path.points[i?i-1:i];
      const auto& b=path.points[std::min(i+1,path.points.size()-1)];
      path.radii.push_back(std::hypot(p.x,p.y));
      path.tangents.push_back(std::atan2(b.y-a.y,b.x-a.x));
      if(i && path.radii[i]<path.radii[i-1]) path.monotonic_radius=false;
    }
  }
  return paths;
}
namespace {
// Distance to segments avoids a bias caused by global-plan sampling density.
double routeDistance(const Pose& p, const std::vector<Point>& route) {
  if (route.empty()) return 0;
  double best=std::numeric_limits<double>::infinity();
  for (size_t i=0;i<route.size();++i) {
    const auto& a=route[i]; const auto& b=route[std::min(i+1,route.size()-1)];
    const double dx=b.x-a.x,dy=b.y-a.y,length=dx*dx+dy*dy;
    const double t=length>1e-12?clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/length,0,1):0;
    const double x=p.x-a.x-t*dx,y=p.y-a.y-t*dy;
    best=std::min(best,x*x+y*y);
  }
  return std::sqrt(best);
}
std::vector<Pose> startSegment(const std::vector<Pose>& full,double length) {
  std::vector<Pose> out;
  double arc=0;
  for (size_t i=0;i<full.size();++i) {
    if(i) arc+=std::hypot(full[i].x-full[i-1].x,full[i].y-full[i-1].y);
    out.push_back(full[i]);
    if(arc>=length) break;
  }
  return out;
}
double meanDeviation(const std::vector<Pose>& path,const std::vector<Point>& route) {
  if(path.empty()) return 0;
  double sum=0;int count=0;
  const size_t step=std::max<size_t>(1,path.size()/8);
  for(size_t i=0;i<path.size();i+=step) {sum+=routeDistance(path[i],route);++count;}
  sum+=routeDistance(path.back(),route);++count;
  return sum/count;
}
Pose lookPoint(const std::vector<Pose>& path,double distance) {
  for(const auto& p:path) if(std::hypot(p.x,p.y)>=distance) return p;
  return path.back();
}
double startCost(const Selection& s,const Point& goal,const std::vector<Point>& route,
                const SearchConfig& cfg,double previous_direction) {
  const Pose look=lookPoint(s.path,cfg.lookahead);
  const double motion_direction=std::atan2(look.y,look.x);
  const double goal_direction=std::atan2(goal.y,goal.x);
  double curvature=0;
  for(size_t i=1;i<s.path.size();++i) curvature+=std::fabs(wrap(s.path[i].yaw-s.path[i-1].yaw));
  const double continuity=std::isfinite(previous_direction)?
      std::fabs(wrap(motion_direction-previous_direction)):0;
  // The near segment dominates steering. A curved continuation cannot win
  // merely by having an endpoint a few millimetres closer to the subgoal.
  return 0.70*meanDeviation(s.path,route)+
      0.60*std::fabs(wrap(motion_direction-goal_direction))+
      0.30*std::fabs(wrap(s.path.front().yaw))+0.35*curvature+
      0.15*continuity+(s.reverse?0.08:0.0);
}
double pathCost(const Selection& s,const Point& goal,const std::vector<Point>& route,
                const SearchConfig& cfg,double previous_direction) {
  const auto& end=s.continuation.back();
  return startCost(s,goal,route,cfg,previous_direction)+
      0.25*meanDeviation(s.continuation,route)+0.45*std::hypot(end.x-goal.x,end.y-goal.y);
}
size_t endIndex(const Primitive& p,double cutoff) {
  if(p.radii.size()==p.points.size() && p.monotonic_radius) {
    const auto end=std::upper_bound(p.radii.begin(),p.radii.end(),cutoff);
    return end==p.radii.begin()?0:static_cast<size_t>(end-p.radii.begin()-1);
  }
  size_t end=0;
  while(end+1<p.points.size() && std::hypot(p.points[end+1].x,p.points[end+1].y)<=cutoff) ++end;
  return end;
}
Selection makeCandidate(const Primitive& primitive,double angle,double scale,double range,
                        double distance,const SearchConfig& cfg) {
  Selection s;s.primitive=primitive.id;s.group=primitive.group;
  s.rotation=static_cast<int>(std::lround(angle*180/kPi/10));
  s.scale=scale;s.range=range;s.reverse=std::fabs(angle)>kPi/2;
  const double cs=std::cos(angle),sn=std::sin(angle);
  double last_x=-100,last_y=-100;
  const size_t last=endIndex(primitive,std::min(range,distance)/scale);
  for(size_t i=0;i<=last;++i) {
    const auto& p=primitive.points[i];
    if(std::hypot(p.x,p.y)*scale>std::min(range,distance)) break;
    const double x=scale*(cs*p.x-sn*p.y),y=scale*(sn*p.x+cs*p.y);
    if(std::hypot(x-last_x,y-last_y)<cfg.sample_step && i+1<primitive.points.size()) continue;
    const auto& a=primitive.points[i?i-1:i];
    const auto& b=primitive.points[std::min(i+1,primitive.points.size()-1)];
    const double tangent=wrap(angle+(primitive.tangents.size()==primitive.points.size()?primitive.tangents[i]:
                                    std::atan2(b.y-a.y,b.x-a.x))+(s.reverse?kPi:0));
    s.continuation.push_back({x,y,tangent});last_x=x;last_y=y;
  }
  s.path=startSegment(s.continuation,cfg.start_length*scale);
  return s;
}
}  // namespace

Selection evaluatePath(const Selection& candidate,const TerrainGrid& grid,
                       const Point& goal,const std::vector<Point>& global_path,
                       const SearchConfig& cfg,double previous_direction) {
  Selection s=candidate;s.valid=false;
  if(s.continuation.size()<2) return s;
  if(s.path.size()<2) s.path=startSegment(s.continuation,cfg.start_length*s.scale);
  if(s.path.size()<2 || !grid.rotationSafe(s.path.front().yaw)) return s;
  double penalty=0;
  for(const auto& p:s.continuation) {
    double cost=0;
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.yaw)||!grid.footprintSafe(p,&cost)) return s;
    penalty=std::max(penalty,cost);
  }
  s.score=pathCost(s,goal,global_path,cfg,previous_direction)+0.8*penalty;
  s.valid=std::isfinite(s.score);
  return s;
}

Selection selectPath(const std::vector<Primitive>& primitives,const TerrainGrid& grid,
                     const Point& goal,const std::vector<Point>& global_path,
                     const SearchConfig& cfg,double previous_direction) {
  Selection best;
  const double goal_dis=std::hypot(goal.x,goal.y),goal_dir=std::atan2(goal.y,goal.x);
  if(goal_dis<0.01||!std::isfinite(goal_dis)) return best;
  struct Candidate {const Primitive* primitive;double bound,order;};
  struct Group {int rotation=0,id=0;double bound=0;std::vector<Candidate> members;std::vector<Pose> start;};
  const Primitive* starts[7]={};
  for(const auto& p:primitives) if(p.group>=0 && p.group<7 && !starts[p.group]) starts[p.group]=&p;
  // Campus's 7 common start paths, each with 49 possible continuations.
  // Rank the start group using its best geometric continuation, then verify
  // full-body clearance of continuations before that group may be followed.
  for(double scale=cfg.path_scale;scale>=cfg.min_path_scale-1e-6;scale-=cfg.scale_step) {
    for(double range=cfg.adjacent_range;range>=cfg.min_path_range-1e-6;range-=cfg.path_range_step) {
      std::vector<Group> groups;
      for(int rotation=-18;rotation<18;++rotation) {
        const double angle=rotation*10*kPi/180;
        if(std::fabs(wrap(angle-goal_dir))>cfg.direction_threshold ||
           (!cfg.two_way && std::fabs(angle)>kPi/2)) continue;
        const size_t offset=groups.size();
        for(int group=0;group<7;++group) {
          Group g;g.rotation=rotation;g.id=group;g.bound=std::numeric_limits<double>::infinity();
          if(starts[group]) {
            auto s=makeCandidate(*starts[group],angle,scale,
                                 std::min(range,cfg.start_length*scale),goal_dis,cfg);
            if(s.path.size()>1) {
              g.bound=startCost(s,goal,global_path,cfg,previous_direction);
              g.start=std::move(s.path);
            }
          }
          groups.push_back(std::move(g));
        }
        const double cs=std::cos(angle),sn=std::sin(angle);
        for(const auto& primitive:primitives) {
          if(primitive.group<0 || primitive.group>=7) continue;
          auto& group=groups[offset+primitive.group];
          if(group.start.size()<2) continue;
          const auto& end=primitive.points[endIndex(primitive,std::min(range,goal_dis)/scale)];
          const double distance=std::hypot(scale*(cs*end.x-sn*end.y)-goal.x,
                                           scale*(sn*end.x+cs*end.y)-goal.y);
          // The actual sampled endpoint is within sample_step of this raw
          // endpoint. This remains a lower bound for safe branch pruning.
          const double bound=group.bound+0.45*std::max(0.0,distance-cfg.sample_step);
          group.members.push_back({&primitive,bound,distance});
        }
      }
      std::sort(groups.begin(),groups.end(),[](const Group& a,const Group& b){
        if(a.bound!=b.bound) return a.bound<b.bound;
        if(a.rotation!=b.rotation) return a.rotation<b.rotation;
        return a.id<b.id;
      });
      int checked=0;
      for(auto& group:groups) {
        if(group.bound>=best.score || checked>=cfg.max_candidates) break;
        std::sort(group.members.begin(),group.members.end(),[](const Candidate& a,const Candidate& b){
          if(a.bound!=b.bound) return a.bound<b.bound;
          if(a.order!=b.order) return a.order<b.order;
          return a.primitive->id<b.primitive->id;
        });
        for(const auto& member:group.members) {
          if(member.bound>=best.score || checked>=cfg.max_candidates) break;
          ++checked;
          auto s=makeCandidate(*member.primitive,group.rotation*10*kPi/180,scale,range,goal_dis,cfg);
          s.path=group.start;
          s=evaluatePath(s,grid,goal,global_path,cfg,previous_direction);
          if(s.valid && s.score<best.score) best=std::move(s);
        }
      }
      if(best.valid) return best;
    }
  }
  return best;
}
}  // namespace warthog_campus_navigation
