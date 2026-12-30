#include <gtest/gtest.h>
#include <warthog_campus_navigation/campus_core.h>
using namespace warthog_campus_navigation;
static std::vector<Point> plane(double gx=0,double gy=0) {
  std::vector<Point> points;
  for(double x=-5;x<5;x+=0.1)for(double y=-5;y<5;y+=0.1)points.push_back({x,y,gx*x+gy*y,0});
  return points;
}
TEST(Campus,LoadsAllPrimitives) {
  const auto paths=loadPrimitives(CAMPUS_PATH_FILE);ASSERT_EQ(343u,paths.size());
  for(const auto& p:paths) {EXPECT_GT(p.points.size(),250u);EXPECT_EQ(0,p.points.front().x);}
}
TEST(Campus,TraversesFlatGround) {
  TerrainGrid grid{Config()};grid.build(plane());
  const auto result=selectPath(loadPrimitives(CAMPUS_PATH_FILE),grid,{3,0,0,0},{{0,0,0,0},{3,0,0,0}},SearchConfig());
  ASSERT_TRUE(result.valid);EXPECT_FALSE(result.reverse);ASSERT_GT(result.path.size(),5u);
  EXPECT_EQ(3,result.group);
  EXPECT_GT(result.path.back().x,1.0);EXPECT_LT(std::fabs(result.path.back().y),0.1);
  EXPECT_GT(result.continuation.back().x,2.5);
}
TEST(Campus,SmallHeadingErrorsKeepStraightStartGroup) {
  TerrainGrid grid{Config()};grid.build(plane());
  const auto paths=loadPrimitives(CAMPUS_PATH_FILE);
  for(double deg: {-2.0,-1.0,-0.33,0.33,1.0,2.0}) {
    const double a=deg*kPi/180;
    const Point goal{3.05*std::cos(a),3.05*std::sin(a),0,0};
    const std::vector<Point> route{{0,0,0,0},{10*std::cos(a),10*std::sin(a),0,0}};
    const auto result=selectPath(paths,grid,goal,route,SearchConfig());
    ASSERT_TRUE(result.valid);EXPECT_EQ(3,result.group);EXPECT_EQ(0,result.rotation);
    for(const auto& p:result.path) EXPECT_NEAR(0,p.y,0.01);
  }
}
TEST(Campus,ChecksWideBodyNotOnlyCenterLine) {
  auto points=plane();points.push_back({1.5,0.65,0.4,0.4});
  TerrainGrid grid{Config()};grid.build(points);
  EXPECT_FALSE(grid.footprintSafe({1.5,0,0}));
  EXPECT_TRUE(grid.footprintSafe({-1.5,0,0}));
}
TEST(Campus,DetectsRotationCollisionAtCorner) {
  auto points=plane();points.push_back({1.03,0,0.5,0.5});
  TerrainGrid grid{Config()};grid.build(points);
  EXPECT_TRUE(grid.footprintSafe({0,0,0}));EXPECT_FALSE(grid.rotationSafe(kPi/2));
}
TEST(Campus,RejectsSteepSlopeAndCrossSlope) {
  Config cfg;TerrainGrid grid(cfg);grid.build(plane(std::tan(35*kPi/180),0));
  EXPECT_FALSE(grid.footprintSafe({2,0,0}));
  grid.build(plane(0,std::tan(22*kPi/180)));
  EXPECT_FALSE(grid.footprintSafe({2,0,0}));EXPECT_TRUE(grid.footprintSafe({2,0,kPi/2}));
}
TEST(Campus,ThinRingArcIsNotASteepSlope) {
  // Two adjacent rows of ground cells with 10 cm registration error.
  std::vector<Point> points;
  for(double y=-1.5;y<=1.5;y+=0.05) {points.push_back({3.0,y,0,0});points.push_back({3.15,y,0.1,0.09});}
  TerrainGrid grid{Config()};grid.build(points);
  EXPECT_TRUE(grid.footprintSafe({3,0,0}));
  points.push_back({3.0,0,0.3,0.3});grid.build(points);
  EXPECT_FALSE(grid.footprintSafe({3,0,0}));  // obstacle height still applies
}
TEST(Campus,UnknownGroundPolicyIsExplicit) {
  Config cfg;cfg.require_ground=true;TerrainGrid grid(cfg);grid.build({});
  EXPECT_FALSE(grid.footprintSafe({2,0,0}));
  cfg.require_ground=false;TerrainGrid permissive(cfg);EXPECT_TRUE(permissive.footprintSafe({2,0,0}));
}
TEST(Campus,PlansAroundObstacle) {
  auto points=plane();
  for(double x=1.6;x<2.1;x+=0.1)for(double y=-0.25;y<0.3;y+=0.1)points.push_back({x,y,0.5,0.5});
  TerrainGrid grid{Config()};grid.build(points);
  const auto result=selectPath(loadPrimitives(CAMPUS_PATH_FILE),grid,{3,0,0,0},{{0,0,0,0},{3,0,0,0}},SearchConfig());
  ASSERT_TRUE(result.valid);
  for(const auto& p:result.path) EXPECT_TRUE(grid.footprintSafe(p));
}
TEST(Campus,NoMotionThroughEnclosingObstacle) {
  auto points=plane();
  for(double a=0;a<2*kPi;a+=0.05)points.push_back({1.05*std::cos(a),1.05*std::sin(a),0.5,0.5});
  TerrainGrid grid{Config()};grid.build(points);
  const auto result=selectPath(loadPrimitives(CAMPUS_PATH_FILE),grid,{3,0,0,0},{},SearchConfig());
  EXPECT_FALSE(result.valid);
}
TEST(Campus,PathScaleNeverShrinksVehicle) {
  Config cfg;auto points=plane();points.push_back({1.3,0.64,0.4,0.4});
  TerrainGrid grid(cfg);grid.build(points);
  SearchConfig search;search.path_scale=search.min_path_scale=0.75;
  const auto result=selectPath(loadPrimitives(CAMPUS_PATH_FILE),grid,{3,0,0,0},{},search);
  if(result.valid) {for(const auto& p:result.path) {EXPECT_TRUE(grid.footprintSafe(p));}}
  EXPECT_FALSE(grid.footprintSafe({1.3,0,0}));
}
int main(int argc,char** argv) {
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
