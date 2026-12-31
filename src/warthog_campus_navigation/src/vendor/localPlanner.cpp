// Vendored from local_planner/src/localPlanner.cpp (system_campus_outdoor.launch); see ../../THIRD_PARTY.md.
// Local changes are listed there. Topics are remapped in local_planner_3D.launch.
#include <algorithm>
#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <ros/ros.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PolygonStamped.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <sensor_msgs/Joy.h>

#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <warthog_campus_navigation/system_planner/footprint_planner.h>
#include <warthog_campus_navigation/system_planner/moving_obstacles.h>
#include <warthog_campus_navigation/system_planner/obstacle_memory.h>

using namespace std;

const double PI = 3.1415926;

#define PLOTPATHSET 1

string pathFolder;
double vehicleLength = 0.6;
double vehicleWidth = 0.6;
double sensorOffsetX = 0;
double sensorOffsetY = 0;
bool twoWayDrive = true;
double laserVoxelSize = 0.05;
double terrainVoxelSize = 0.2;
bool useTerrainAnalysis = false;
bool checkObstacle = true;
bool checkRotObstacle = false;
double adjacentRange = 7.0;
double obstacleHeightThre = 0.2;
double groundHeightThre = 0.1;
double costHeightThre = 0.1;
double costScore = 0.02;
bool useCost = false;
const int laserCloudStackNum = 1;
int laserCloudCount = 0;
int pointPerPathThre = 2;
double minRelZ = -0.5;
double maxRelZ = 0.25;
double maxSpeed = 1.0;
double dirWeight = 0.02;
double dirThre = 90.0;
bool dirToVehicle = false;
double pathScale = 1.0;
double minPathScale = 0.75;
double pathScaleStep = 0.25;
bool pathScaleBySpeed = true;
double minPathRange = 1.0;
double pathRangeStep = 0.5;
bool pathRangeBySpeed = true;
bool pathCropByGoal = true;
bool autonomyMode = false;
double autonomySpeed = 1.0;
double joyToSpeedDelay = 2.0;
double joyToCheckObstacleDelay = 5.0;
double goalClearRange = 0.5;
double goalX = 0;
double goalY = 0;

// Footprint based collision checking. Off by default: other launch files keep
// the original CMU behaviour.
bool useFootprintCollision = false;
double footprintSafetyMargin = 0.25;
double footprintSampleStep = 0.05;
double footprintCenterX = 0;    // body centre relative to the control centre
double footprintCenterY = 0;
double sensorOffsetZ = 0;       // LiDAR above base_link, for the tilt correction
double sensorHeight = 1.23;     // LiDAR above ground, marker display only
bool useClearanceCost = true;
double clearanceWeight = 0.5;
double preferredClearance = 0.4;
double directGoalAngle = 0;      // deg, straight to a goal this close to the driving direction, 0: off
double directTurnDistance = 0.75; // m, over which the robot turns to it
double directTurnDamping = 0;    // s, a turn already under way is steered back this much earlier
double footprintRolloutMargin = 0.10;
double terrainTimeout = 0.5;
double odomTimeout = 0.5;
bool useObstacleMemory = true;
double obstacleMemoryRange = 3.0;
double obstacleMemoryClearTime = 2.0;
double obstacleMemoryMaxTime = 4.0;
int minObstaclePoints = 3;      // fewer points close together are a stray return
double nearObstacleSpeed = 0;   // m/s beside obstacles, 0: no limit
double nearObstacleDistance = 0.6;  // m, path clearance for full speed
double lidarMinRange = 1.2;     // min_distance of the LiDAR driver
bool publishFootprintMarkers = true;
double movingObstacleSpeed = 0;     // m/s, slowest speed for moving obstacles, 0: off
double movingObstacleHorizon = 3.0; // s, how far their way is predicted
bool movingObstacleDodge = true;    // also prefer paths that pass them clear
const double movingObstacleTimeout = 0.5;  // s, older reports are ignored

local_planner::FootprintPlanner footprintPlanner;
local_planner::ObstacleMemory obstacleMemory;
std::vector<char> footprintValid(36 * 343, 0);
double terrainCloudTime = 0;
float vehicleSpeedMeasured = 0, vehicleYawRateMeasured = 0;
std::vector<local_planner::MovingObstacle> movingObstacles;  // map frame, at movingObstacleTime
double movingObstacleTime = 0;

float joySpeed = 0;
float joySpeedRaw = 0;
float joyDir = 0;

const int pathNum = 343;
const int groupNum = 7;
float gridVoxelSize = 0.02;
float searchRadius = 0.45;
float gridVoxelOffsetX = 3.2;
float gridVoxelOffsetY = 4.5;
const int gridVoxelNumX = 161;
const int gridVoxelNumY = 451;
const int gridVoxelNum = gridVoxelNumX * gridVoxelNumY;

pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudStack[laserCloudStackNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr boundaryCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr addedObstacles(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZ>::Ptr startPaths[groupNum];
#if PLOTPATHSET == 1
pcl::PointCloud<pcl::PointXYZI>::Ptr paths[pathNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr freePaths(new pcl::PointCloud<pcl::PointXYZI>());
#endif

int pathList[pathNum] = {0};
float endDirPathList[pathNum] = {0};
int clearPathList[36 * pathNum] = {0};
float pathPenaltyList[36 * pathNum] = {0};
float clearPathPerGroupScore[36 * groupNum] = {0};
std::vector<int> correspondences[gridVoxelNum];

bool newLaserCloud = false;
bool newTerrainCloud = false;

double odomTime = 0;
double joyTime = 0;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

pcl::VoxelGrid<pcl::PointXYZI> laserDwzFilter, terrainDwzFilter;

void odometryHandler(const nav_msgs::Odometry::ConstPtr& odom)
{
  odomTime = odom->header.stamp.toSec();

  double roll, pitch, yaw;
  geometry_msgs::Quaternion geoQuat = odom->pose.pose.orientation;
  tf::Matrix3x3(tf::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w)).getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x - cos(yaw) * sensorOffsetX + sin(yaw) * sensorOffsetY;
  vehicleY = odom->pose.pose.position.y - sin(yaw) * sensorOffsetX - cos(yaw) * sensorOffsetY;
  vehicleZ = odom->pose.pose.position.z;
  vehicleSpeedMeasured = odom->twist.twist.linear.x;
  vehicleYawRateMeasured = odom->twist.twist.angular.z;
}

void clearingHandler(const std_msgs::Float32::ConstPtr& dis)
{
  obstacleMemory.clear();
}

void laserCloudHandler(const sensor_msgs::PointCloud2ConstPtr& laserCloud2)
{
  if (!useTerrainAnalysis) {
    terrainCloudTime = laserCloud2->header.stamp.toSec();
    laserCloud->clear();
    pcl::fromROSMsg(*laserCloud2, *laserCloud);

    pcl::PointXYZI point;
    laserCloudCrop->clear();
    int laserCloudSize = laserCloud->points.size();
    for (int i = 0; i < laserCloudSize; i++) {
      point = laserCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        laserCloudCrop->push_back(point);
      }
    }

    laserCloudDwz->clear();
    laserDwzFilter.setInputCloud(laserCloudCrop);
    laserDwzFilter.filter(*laserCloudDwz);

    newLaserCloud = true;
  }
}

void terrainCloudHandler(const sensor_msgs::PointCloud2ConstPtr& terrainCloud2)
{
  if (useTerrainAnalysis) {
    terrainCloudTime = terrainCloud2->header.stamp.toSec();
    terrainCloud->clear();
    pcl::fromROSMsg(*terrainCloud2, *terrainCloud);

    pcl::PointXYZI point;
    terrainCloudCrop->clear();
    int terrainCloudSize = terrainCloud->points.size();
    for (int i = 0; i < terrainCloudSize; i++) {
      point = terrainCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange && (point.intensity > obstacleHeightThre || useCost)) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        terrainCloudCrop->push_back(point);
      }
    }

    terrainCloudDwz->clear();
    terrainDwzFilter.setInputCloud(terrainCloudCrop);
    terrainDwzFilter.filter(*terrainCloudDwz);

    newTerrainCloud = true;
  }
}

void joystickHandler(const sensor_msgs::Joy::ConstPtr& joy)
{
  joyTime = ros::Time::now().toSec();

  joySpeedRaw = sqrt(joy->axes[3] * joy->axes[3] + joy->axes[4] * joy->axes[4]);
  joySpeed = joySpeedRaw;
  if (joySpeed > 1.0) joySpeed = 1.0;
  if (joy->axes[4] == 0) joySpeed = 0;

  if (joySpeed > 0) {
    joyDir = atan2(joy->axes[3], joy->axes[4]) * 180 / PI;
    if (joy->axes[4] < 0) joyDir *= -1;
  }

  if (joy->axes[4] < 0 && !twoWayDrive) joySpeed = 0;

  if (joy->axes[2] > -0.1) {
    autonomyMode = false;
  } else {
    autonomyMode = true;
  }

  if (joy->axes[5] > -0.1) {
    checkObstacle = true;
  } else {
    checkObstacle = false;
  }
}

void goalHandler(const geometry_msgs::PointStamped::ConstPtr& goal)
{
  goalX = goal->point.x;
  goalY = goal->point.y;
}

void speedHandler(const std_msgs::Float32::ConstPtr& speed)
{
  double speedTime = ros::Time::now().toSec();

  if (autonomyMode && speedTime - joyTime > joyToSpeedDelay && joySpeedRaw == 0) {
    joySpeed = speed->data / maxSpeed;

    if (joySpeed < 0) joySpeed = 0;
    else if (joySpeed > 1.0) joySpeed = 1.0;
  }
}

void boundaryHandler(const geometry_msgs::PolygonStamped::ConstPtr& boundary)
{
  boundaryCloud->clear();
  pcl::PointXYZI point, point1, point2;
  int boundarySize = boundary->polygon.points.size();

  if (boundarySize >= 1) {
    point2.x = boundary->polygon.points[0].x;
    point2.y = boundary->polygon.points[0].y;
    point2.z = boundary->polygon.points[0].z;
  }

  for (int i = 0; i < boundarySize; i++) {
    point1 = point2;

    point2.x = boundary->polygon.points[i].x;
    point2.y = boundary->polygon.points[i].y;
    point2.z = boundary->polygon.points[i].z;

    if (point1.z == point2.z) {
      float disX = point1.x - point2.x;
      float disY = point1.y - point2.y;
      float dis = sqrt(disX * disX + disY * disY);

      int pointNum = int(dis / terrainVoxelSize) + 1;
      for (int pointID = 0; pointID < pointNum; pointID++) {
        point.x = float(pointID) / float(pointNum) * point1.x + (1.0 - float(pointID) / float(pointNum)) * point2.x;
        point.y = float(pointID) / float(pointNum) * point1.y + (1.0 - float(pointID) / float(pointNum)) * point2.y;
        point.z = 0;
        point.intensity = 100.0;

        for (int j = 0; j < pointPerPathThre; j++) {
          boundaryCloud->push_back(point);
        }
      }
    }
  }
}

void addedObstaclesHandler(const sensor_msgs::PointCloud2ConstPtr& addedObstacles2)
{
  addedObstacles->clear();
  pcl::fromROSMsg(*addedObstacles2, *addedObstacles);

  int addedObstaclesSize = addedObstacles->points.size();
  for (int i = 0; i < addedObstaclesSize; i++) {
    addedObstacles->points[i].intensity = 200.0;
  }
}

void movingObstaclesHandler(const sensor_msgs::PointCloud2ConstPtr& msg)
{
  movingObstacles.clear();
  movingObstacleTime = msg->header.stamp.toSec();
  if (msg->width * msg->height == 0) return;
  sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), vx(*msg, "vx"), vy(*msg, "vy"),
                                               radius(*msg, "radius"), id(*msg, "id");
  for (; x != x.end(); ++x, ++y, ++vx, ++vy, ++radius, ++id) {
    if (isfinite(*x) && isfinite(*y) && isfinite(*vx) && isfinite(*vy) && isfinite(*radius))
      movingObstacles.push_back({*x, *y, *vx, *vy, *radius, int(*id)});
  }
}

void checkObstacleHandler(const std_msgs::Bool::ConstPtr& checkObs)
{
  double checkObsTime = ros::Time::now().toSec();

  if (autonomyMode && checkObsTime - joyTime > joyToCheckObstacleDelay) {
    checkObstacle = checkObs->data;
  }
}

int readPlyHeader(FILE *filePtr)
{
  char str[50];
  int val, pointNum;
  string strCur, strLast;
  while (strCur != "end_header") {
    val = fscanf(filePtr, "%s", str);
    if (val != 1) {
      printf ("\nError reading input files, exit.\n\n");
      exit(1);
    }

    strLast = strCur;
    strCur = string(str);

    if (strCur == "vertex" && strLast == "element") {
      val = fscanf(filePtr, "%d", &pointNum);
      if (val != 1) {
        printf ("\nError reading input files, exit.\n\n");
        exit(1);
      }
    }
  }

  return pointNum;
}

void readStartPaths()
{
  string fileName = pathFolder + "/startPaths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZ point;
  int val1, val2, val3, val4, groupID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    if (groupID >= 0 && groupID < groupNum) {
      startPaths[groupID]->push_back(point);
    }
  }

  fclose(filePtr);
}

#if PLOTPATHSET == 1
void readPaths()
{
  string fileName = pathFolder + "/paths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZI point;
  int pointSkipNum = 30;
  int pointSkipCount = 0;
  int val1, val2, val3, val4, val5, pathID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%f", &point.intensity);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    if (pathID >= 0 && pathID < pathNum) {
      pointSkipCount++;
      if (pointSkipCount > pointSkipNum) {
        paths[pathID]->push_back(point);
        pointSkipCount = 0;
      }
    }
  }

  fclose(filePtr);
}
#endif

void readPathList()
{
  string fileName = pathFolder + "/pathList.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  if (pathNum != readPlyHeader(filePtr)) {
    printf ("\nIncorrect path number, exit.\n\n");
    exit(1);
  }

  int val1, val2, val3, val4, val5, pathID, groupID;
  float endX, endY, endZ;
  for (int i = 0; i < pathNum; i++) {
    val1 = fscanf(filePtr, "%f", &endX);
    val2 = fscanf(filePtr, "%f", &endY);
    val3 = fscanf(filePtr, "%f", &endZ);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    if (pathID >= 0 && pathID < pathNum && groupID >= 0 && groupID < groupNum) {
      pathList[pathID] = groupID;
      endDirPathList[pathID] = 2.0 * atan2(endY, endX) * 180 / PI;
    }
  }

  fclose(filePtr);
}

void readCorrespondences()
{
  string fileName = pathFolder + "/correspondences.txt";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int val1, gridVoxelID, pathID;
  for (int i = 0; i < gridVoxelNum; i++) {
    val1 = fscanf(filePtr, "%d", &gridVoxelID);
    if (val1 != 1) {
      printf ("\nError reading input files, exit.\n\n");
        exit(1);
    }

    while (1) {
      val1 = fscanf(filePtr, "%d", &pathID);
      if (val1 != 1) {
        printf ("\nError reading input files, exit.\n\n");
          exit(1);
      }

      if (pathID != -1) {
        if (gridVoxelID >= 0 && gridVoxelID < gridVoxelNum && pathID >= 0 && pathID < pathNum) {
          correspondences[gridVoxelID].push_back(pathID);
        }
      } else {
        break;
      }
    }
  }

  fclose(filePtr);
}

// Every vertex of paths.ply; readPaths() keeps only one in 31 for display.
void readFootprintLibrary()
{
  string fileName = pathFolder + "/paths.ply";
  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf ("\nCannot read input files, exit.\n\n");
    exit(1);
  }
  int pointNum = readPlyHeader(filePtr);
  std::vector<std::vector<local_planner::Point2>> points(pathNum);
  float x, y, z;
  int pathID, groupID;
  for (int i = 0; i < pointNum; i++) {
    if (fscanf(filePtr, "%f %f %f %d %d", &x, &y, &z, &pathID, &groupID) != 5 || pathID < 0 || pathID >= pathNum) {
      printf ("\nError reading input files, exit.\n\n");
      exit(1);
    }
    points[pathID].push_back({x, y});
  }
  fclose(filePtr);
  for (int i = 0; i < pathNum; i++) {
    if (points[i].size() < 2) {
      printf ("\nIncomplete path library, exit.\n\n");
      exit(1);
    }
  }
  footprintPlanner.library.load(points, 1.0);
}

// Horizontal position of base_link in the yaw aligned vehicle frame. The state
// is the LiDAR pose: on a slope the LiDAR leans away from the body centre
// (0.93 m high, 10 deg: 0.16 m), which has to be removed from clearances.
void bodyCenterOffset(float &x, float &y)
{
  x = -sensorOffsetZ * cos(vehicleRoll) * sin(vehiclePitch);
  y = sensorOffsetZ * sin(vehicleRoll);
}

// Moving obstacles relative to the body centre, where they are by now. None when
// the tracker is off or silent: the planner then works as without it.
std::vector<local_planner::MovingObstacle> relativeMovingObstacles()
{
  std::vector<local_planner::MovingObstacle> relative;
  const double age = ros::Time::now().toSec() - movingObstacleTime;
  if (movingObstacles.empty() || age < -0.1 || age > movingObstacleTimeout) return relative;
  float offX, offY;
  bodyCenterOffset(offX, offY);
  const double c = cos(vehicleYaw), s = sin(vehicleYaw);
  for (const auto& o : movingObstacles) {
    const double dx = o.x + o.vx * age - vehicleX, dy = o.y + o.vy * age - vehicleY;
    relative.push_back({dx * c + dy * s - offX, -dx * s + dy * c - offY,
                        o.vx * c + o.vy * s, -o.vx * s + o.vy * c, o.radius, o.id});
  }
  return relative;
}

// Obstacles for the footprint checker, relative to the body centre. Uses every
// point above the obstacle threshold, not the 0.2 m voxel centroids.
std::vector<local_planner::Point2> footprintObstacles()
{
  float offX, offY;
  bodyCenterOffset(offX, offY);
  const float c = cos(vehicleYaw), s = sin(vehicleYaw);
  std::vector<local_planner::Point2> obstacles;
  const auto add = [&](float mapX, float mapY) {
    const float dx = mapX - vehicleX, dy = mapY - vehicleY;
    obstacles.push_back({dx * c + dy * s - offX, -dx * s + dy * c - offY});
  };
  std::vector<local_planner::ObstaclePoint> seen;
  if (useTerrainAnalysis) {
    for (const auto& p : terrainCloudCrop->points) {
      if (p.intensity > obstacleHeightThre) {
        add(p.x, p.y);
        seen.push_back({p.x, p.y, p.intensity});
      }
    }
  } else {
    for (const auto& p : plannerCloud->points) {
      if (p.z - vehicleZ > minRelZ && p.z - vehicleZ < maxRelZ) add(p.x, p.y);
    }
  }
  if (useObstacleMemory && useTerrainAnalysis) {
    const double cx = vehicleX + c * offX - s * offY, cy = vehicleY + s * offX + c * offY;
    obstacleMemory.update(seen, cx, cy, vehicleYaw, terrainCloudTime);
    obstacleMemory.hidden(cx, cy, [&](float x, float y, float) { add(x, y); });
  }
  local_planner::dropSparse(obstacles, minObstaclePoints);
  // Nothing can stand where the robot is: returns inside the body are not obstacles.
  const local_planner::Sample here = local_planner::makeSample({0, 0, 0});
  obstacles.erase(std::remove_if(obstacles.begin(), obstacles.end(), [&](const local_planner::Point2& o) {
    return local_planner::pointInFootprint(o, here, footprintPlanner.footprint, 0);
  }), obstacles.end());
  for (const auto& p : boundaryCloud->points) add(p.x, p.y);
  for (const auto& p : addedObstacles->points) add(p.x, p.y);
  return obstacles;
}

// Speed limit for moving obstacles that are going to meet the robot. Between
// movingObstacleSpeed and full: it slows down, it never stops the robot.
local_planner::MovingLimit movingObstacleLimit(const std::vector<local_planner::Pose2>& path, double full)
{
  if (path.size() < 2) return {full, -1, -1};
  const bool reverse = local_planner::drivesReverse(atan2(path.back().y, path.back().x), twoWayDrive);
  // With dodging the path already leads round them: only the path counts, or
  // the turn away from somebody would slow the robot down as well.
  return local_planner::movingSpeedLimit(path, reverse, vehicleSpeedMeasured, vehicleYawRateMeasured, relativeMovingObstacles(),
                                         footprintPlanner.footprint, full, movingObstacleSpeed, movingObstacleHorizon,
                                         !movingObstacleDodge);
}

visualization_msgs::Marker footprintMarker(const char* ns, int type, float r, float g, float b, float width)
{
  visualization_msgs::Marker m;
  m.header.frame_id = "vehicle";
  m.header.stamp = ros::Time().fromSec(odomTime);
  m.ns = ns;
  m.type = type;
  m.action = visualization_msgs::Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = width;
  m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0;
  m.lifetime = ros::Duration(1.0);
  return m;
}

// Outline as line segments, so many poses fit into one marker.
void addOutline(visualization_msgs::Marker& m, const local_planner::Pose2& pose, double margin)
{
  const local_planner::Footprint& f = footprintPlanner.footprint;
  float offX, offY;
  bodyCenterOffset(offX, offY);
  const double lx[4] = {f.front + margin, f.front + margin, -f.rear - margin, -f.rear - margin};
  const double ly[4] = {f.left + margin, -f.right - margin, -f.right - margin, f.left + margin};
  for (int i = 0; i < 4; i++) {
    for (int k : {i, (i + 1) % 4}) {
      geometry_msgs::Point p;
      p.x = pose.x + cos(pose.yaw) * lx[k] - sin(pose.yaw) * ly[k] + offX;
      p.y = pose.y + sin(pose.yaw) * lx[k] + cos(pose.yaw) * ly[k] + offY;
      p.z = -sensorHeight + 0.05;
      m.points.push_back(p);
    }
  }
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "localPlanner");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate = ros::NodeHandle("~");

  nhPrivate.getParam("pathFolder", pathFolder);
  nhPrivate.getParam("vehicleLength", vehicleLength);
  nhPrivate.getParam("vehicleWidth", vehicleWidth);
  nhPrivate.getParam("sensorOffsetX", sensorOffsetX);
  nhPrivate.getParam("sensorOffsetY", sensorOffsetY);
  nhPrivate.getParam("twoWayDrive", twoWayDrive);
  nhPrivate.getParam("laserVoxelSize", laserVoxelSize);
  nhPrivate.getParam("terrainVoxelSize", terrainVoxelSize);
  nhPrivate.getParam("useTerrainAnalysis", useTerrainAnalysis);
  nhPrivate.getParam("checkObstacle", checkObstacle);
  nhPrivate.getParam("checkRotObstacle", checkRotObstacle);
  nhPrivate.getParam("adjacentRange", adjacentRange);
  nhPrivate.getParam("obstacleHeightThre", obstacleHeightThre);
  nhPrivate.getParam("groundHeightThre", groundHeightThre);
  nhPrivate.getParam("costHeightThre", costHeightThre);
  nhPrivate.getParam("costScore", costScore);
  nhPrivate.getParam("useCost", useCost);
  nhPrivate.getParam("pointPerPathThre", pointPerPathThre);
  nhPrivate.getParam("minRelZ", minRelZ);
  nhPrivate.getParam("maxRelZ", maxRelZ);
  nhPrivate.getParam("maxSpeed", maxSpeed);
  nhPrivate.getParam("dirWeight", dirWeight);
  nhPrivate.getParam("dirThre", dirThre);
  nhPrivate.getParam("dirToVehicle", dirToVehicle);
  nhPrivate.getParam("pathScale", pathScale);
  nhPrivate.getParam("minPathScale", minPathScale);
  nhPrivate.getParam("pathScaleStep", pathScaleStep);
  nhPrivate.getParam("pathScaleBySpeed", pathScaleBySpeed);
  nhPrivate.getParam("minPathRange", minPathRange);
  nhPrivate.getParam("pathRangeStep", pathRangeStep);
  nhPrivate.getParam("pathRangeBySpeed", pathRangeBySpeed);
  nhPrivate.getParam("pathCropByGoal", pathCropByGoal);
  nhPrivate.getParam("autonomyMode", autonomyMode);
  nhPrivate.getParam("autonomySpeed", autonomySpeed);
  nhPrivate.getParam("joyToSpeedDelay", joyToSpeedDelay);
  nhPrivate.getParam("joyToCheckObstacleDelay", joyToCheckObstacleDelay);
  nhPrivate.getParam("goalClearRange", goalClearRange);
  nhPrivate.getParam("goalX", goalX);
  nhPrivate.getParam("goalY", goalY);
  nhPrivate.getParam("useFootprintCollisionCheck", useFootprintCollision);
  nhPrivate.getParam("footprintSafetyMargin", footprintSafetyMargin);
  nhPrivate.getParam("footprintSampleStep", footprintSampleStep);
  nhPrivate.getParam("footprintCenterX", footprintCenterX);
  nhPrivate.getParam("footprintCenterY", footprintCenterY);
  nhPrivate.getParam("footprintRolloutMargin", footprintRolloutMargin);
  nhPrivate.getParam("sensorOffsetZ", sensorOffsetZ);
  nhPrivate.getParam("sensorHeight", sensorHeight);
  nhPrivate.getParam("useClearanceCost", useClearanceCost);
  nhPrivate.getParam("clearanceWeight", clearanceWeight);
  nhPrivate.getParam("preferredClearance", preferredClearance);
  nhPrivate.getParam("directGoalAngle", directGoalAngle);
  nhPrivate.getParam("directTurnDistance", directTurnDistance);
  nhPrivate.getParam("directTurnDamping", directTurnDamping);
  nhPrivate.getParam("terrainTimeout", terrainTimeout);
  nhPrivate.getParam("odomTimeout", odomTimeout);
  nhPrivate.getParam("useObstacleMemory", useObstacleMemory);
  nhPrivate.getParam("obstacleMemoryRange", obstacleMemoryRange);
  nhPrivate.getParam("obstacleMemoryClearTime", obstacleMemoryClearTime);
  nhPrivate.getParam("obstacleMemoryMaxTime", obstacleMemoryMaxTime);
  nhPrivate.getParam("minObstaclePoints", minObstaclePoints);
  nhPrivate.getParam("lidarMinRange", lidarMinRange);
  nhPrivate.getParam("nearObstacleSpeed", nearObstacleSpeed);
  nhPrivate.getParam("nearObstacleDistance", nearObstacleDistance);
  nhPrivate.getParam("publishFootprintMarkers", publishFootprintMarkers);
  nhPrivate.getParam("movingObstacleSpeed", movingObstacleSpeed);
  nhPrivate.getParam("movingObstacleHorizon", movingObstacleHorizon);
  nhPrivate.getParam("movingObstacleDodge", movingObstacleDodge);

  if (useFootprintCollision) {
    if (!(vehicleLength > 0) || !(vehicleWidth > 0) || !(footprintSafetyMargin >= 0) || !(footprintRolloutMargin >= 0) ||
        !(footprintSampleStep >= 0.01 && footprintSampleStep <= 0.2) || !(preferredClearance >= 0) ||
        !(directGoalAngle >= 0 && directGoalAngle <= 45) || !(directTurnDistance > 0) || !(directTurnDamping >= 0) ||
        !(clearanceWeight >= 0 && clearanceWeight <= 1) || !(terrainTimeout > 0) || !(odomTimeout > 0) ||
        !(movingObstacleSpeed >= 0) || !(movingObstacleHorizon > 0 && movingObstacleHorizon <= 10) ||
        fabs(footprintCenterX) >= vehicleLength / 2 || fabs(footprintCenterY) >= vehicleWidth / 2) {
      ROS_FATAL("Invalid footprint collision parameters.");
      return 1;
    }
    if (useClearanceCost && preferredClearance <= footprintSafetyMargin) {
      ROS_WARN("preferredClearance <= footprintSafetyMargin: the clearance cost has no effect.");
    }
    if (useCost) {
      ROS_WARN("useCost is on: points below obstacleHeightThre only add cost, they are not hard obstacles.");
    }
    local_planner::Footprint& f = footprintPlanner.footprint;
    f.front = vehicleLength / 2 + footprintCenterX;
    f.rear = vehicleLength / 2 - footprintCenterX;
    f.left = vehicleWidth / 2 + footprintCenterY;
    f.right = vehicleWidth / 2 - footprintCenterY;
    f.margin = footprintSafetyMargin;
    footprintPlanner.step = footprintSampleStep;
    footprintPlanner.two_way = twoWayDrive;
    footprintPlanner.use_clearance = useClearanceCost;
    footprintPlanner.clearance_weight = clearanceWeight;
    footprintPlanner.preferred_clearance = preferredClearance;
    footprintPlanner.direct_angle = directGoalAngle * PI / 180.0;
    footprintPlanner.direct_turn = directTurnDistance;
    footprintPlanner.direct_damping = directTurnDamping;
    footprintPlanner.rollout_margin = min(footprintRolloutMargin, footprintSafetyMargin);
    local_planner::FollowerModel& m = footprintPlanner.follower;
    nhPrivate.getParam("followerLookAheadDis", m.lookahead);
    nhPrivate.getParam("followerYawRateGain", m.yaw_gain);
    nhPrivate.getParam("followerMaxYawRate", m.max_yaw_rate);
    nhPrivate.getParam("followerMaxAccel", m.max_accel);
    nhPrivate.getParam("followerMaxYawAccel", m.max_yaw_accel);
    nhPrivate.getParam("followerDirDiffThre", m.drive_angle);
    nhPrivate.getParam("followerStopDisThre", m.stop_distance);
    nhPrivate.getParam("followerArcAngle", m.arc_angle);
    nhPrivate.getParam("followerSlowDwnDisThre", m.slow_distance);
    obstacleMemory.range = obstacleMemoryRange;
    obstacleMemory.clear_time = obstacleMemoryClearTime;
    obstacleMemory.max_hidden = obstacleMemoryMaxTime;
    obstacleMemory.body = f;
    obstacleMemory.view.min_range = lidarMinRange;
    obstacleMemory.view.x = sensorOffsetX;
    obstacleMemory.view.y = sensorOffsetY;
    obstacleMemory.view.z = sensorOffsetZ;
    obstacleMemory.view.base_height = sensorHeight - sensorOffsetZ;
    ROS_INFO("Footprint check ON: body front %.2f rear %.2f left %.2f right %.2f m, margin %.2f m, step %.2f m.",
             f.front, f.rear, f.left, f.right, f.margin, footprintSampleStep);
  } else {
    ROS_WARN("Footprint check OFF: original CMU check with a %.2f m radius times pathScale.", searchRadius);
  }

  ros::Subscriber subOdometry = nh.subscribe<nav_msgs::Odometry>
                                ("/state_estimation", 5, odometryHandler);

  ros::Subscriber subLaserCloud = nh.subscribe<sensor_msgs::PointCloud2>
                                  ("/registered_scan", 5, laserCloudHandler);

  ros::Subscriber subTerrainCloud = nh.subscribe<sensor_msgs::PointCloud2>
                                    ("/terrain_map", 5, terrainCloudHandler);

  ros::Subscriber subJoystick = nh.subscribe<sensor_msgs::Joy> ("/joy", 5, joystickHandler);

  ros::Subscriber subGoal = nh.subscribe<geometry_msgs::PointStamped> ("/way_point", 5, goalHandler);

  ros::Subscriber subSpeed = nh.subscribe<std_msgs::Float32> ("/speed", 5, speedHandler);

  ros::Subscriber subBoundary = nh.subscribe<geometry_msgs::PolygonStamped> ("/navigation_boundary", 5, boundaryHandler);

  ros::Subscriber subAddedObstacles = nh.subscribe<sensor_msgs::PointCloud2> ("/added_obstacles", 5, addedObstaclesHandler);

  ros::Subscriber subCheckObstacle = nh.subscribe<std_msgs::Bool> ("/check_obstacle", 5, checkObstacleHandler);

  ros::Subscriber subMovingObstacles;
  if (movingObstacleSpeed > 0) subMovingObstacles = nh.subscribe<sensor_msgs::PointCloud2> ("/moving_obstacles", 2, movingObstaclesHandler);

  ros::Subscriber subClearing = nh.subscribe<std_msgs::Float32> ("/map_clearing", 5, clearingHandler);

  ros::Publisher pubPath = nh.advertise<nav_msgs::Path> ("/path", 5);
  nav_msgs::Path path;

  ros::Publisher pubFootprint = nh.advertise<visualization_msgs::Marker> ("/local_planner/robot_footprint", 2);
  ros::Publisher pubSafety = nh.advertise<visualization_msgs::Marker> ("/local_planner/safety_footprint", 2);
  ros::Publisher pubSwept = nh.advertise<visualization_msgs::Marker> ("/local_planner/selected_swept_footprint", 2);
  ros::Publisher pubCollision = nh.advertise<visualization_msgs::Marker> ("/local_planner/collision_points", 2);
  ros::Publisher pubStatus = nh.advertise<std_msgs::String> ("/local_planner/status", 5);
  double computeSum = 0, computeMax = 0;
  int computeNum = 0;
  ros::WallTime statTime = ros::WallTime::now(), markerTime;
  double staleStopTime = 0;
  double startTime = 0;

  #if PLOTPATHSET == 1
  ros::Publisher pubFreePaths = nh.advertise<sensor_msgs::PointCloud2> ("/free_paths", 2);
  #endif

  //ros::Publisher pubLaserCloud = nh.advertise<sensor_msgs::PointCloud2> ("/stacked_scans", 2);

  printf ("\nReading path files.\n");

  if (autonomyMode) {
    joySpeed = autonomySpeed / maxSpeed;

    if (joySpeed < 0) joySpeed = 0;
    else if (joySpeed > 1.0) joySpeed = 1.0;
  }

  for (int i = 0; i < laserCloudStackNum; i++) {
    laserCloudStack[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  for (int i = 0; i < groupNum; i++) {
    startPaths[i].reset(new pcl::PointCloud<pcl::PointXYZ>());
  }
  #if PLOTPATHSET == 1
  for (int i = 0; i < pathNum; i++) {
    paths[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  #endif
  for (int i = 0; i < gridVoxelNum; i++) {
    correspondences[i].resize(0);
  }

  laserDwzFilter.setLeafSize(laserVoxelSize, laserVoxelSize, laserVoxelSize);
  terrainDwzFilter.setLeafSize(terrainVoxelSize, terrainVoxelSize, terrainVoxelSize);

  readStartPaths();
  #if PLOTPATHSET == 1
  readPaths();
  #endif
  readPathList();
  readCorrespondences();
  if (useFootprintCollision) readFootprintLibrary();

  printf ("\nInitialization complete.\n\n");

  ros::Rate rate(100);
  bool status = ros::ok();
  while (status) {
    ros::spinOnce();

    // Without fresh obstacles or pose no path can be called safe: publish a stop
    // path instead of leaving the last one active.
    bool dataStale = false;
    if (useFootprintCollision) {
      const double now = ros::Time::now().toSec();
      if (startTime == 0 || now < startTime) startTime = now;
      const bool terrainStale = fabs(now - terrainCloudTime) > terrainTimeout;
      const bool odomStale = fabs(now - odomTime) > odomTimeout;
      dataStale = terrainStale || odomStale;
      if (dataStale) {
        newLaserCloud = false;
        newTerrainCloud = false;
        if (fabs(now - staleStopTime) >= 0.1) {
          staleStopTime = now;
          path.poses.assign(1, geometry_msgs::PoseStamped());
          path.header.stamp = ros::Time().fromSec(now);
          path.header.frame_id = "vehicle";
          pubPath.publish(path);
          std_msgs::String status;
          status.data = terrainStale ? "state=STOP_STALE_TERRAIN" : "state=STOP_STALE_ODOM";
          pubStatus.publish(status);
          if (now - startTime > 5.0) {
            ROS_WARN_THROTTLE(2.0, "localPlanner stop: %s data is stale (terrain %.2f s, odometry %.2f s).",
                              terrainStale ? "terrain" : "odometry", now - terrainCloudTime, now - odomTime);
          }
        }
      }
    }

    if (newLaserCloud || newTerrainCloud) {
      const ros::WallTime computeStart = ros::WallTime::now();
      if (newLaserCloud) {
        newLaserCloud = false;

        laserCloudStack[laserCloudCount]->clear();
        *laserCloudStack[laserCloudCount] = *laserCloudDwz;
        laserCloudCount = (laserCloudCount + 1) % laserCloudStackNum;

        plannerCloud->clear();
        for (int i = 0; i < laserCloudStackNum; i++) {
          *plannerCloud += *laserCloudStack[i];
        }
      }

      if (newTerrainCloud) {
        newTerrainCloud = false;

        plannerCloud->clear();
        *plannerCloud = *terrainCloudDwz;
      }

      float sinVehicleRoll = sin(vehicleRoll);
      float cosVehicleRoll = cos(vehicleRoll);
      float sinVehiclePitch = sin(vehiclePitch);
      float cosVehiclePitch = cos(vehiclePitch);
      float sinVehicleYaw = sin(vehicleYaw);
      float cosVehicleYaw = cos(vehicleYaw);

      pcl::PointXYZI point;
      plannerCloudCrop->clear();
      int plannerCloudSize = plannerCloud->points.size();
      for (int i = 0; i < plannerCloudSize; i++) {
        float pointX1 = plannerCloud->points[i].x - vehicleX;
        float pointY1 = plannerCloud->points[i].y - vehicleY;
        float pointZ1 = plannerCloud->points[i].z - vehicleZ;

        point.x = pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
        point.y = -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
        point.z = pointZ1;
        point.intensity = plannerCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange && ((point.z > minRelZ && point.z < maxRelZ) || useTerrainAnalysis)) {
          plannerCloudCrop->push_back(point);
        }
      }

      int boundaryCloudSize = boundaryCloud->points.size();
      for (int i = 0; i < boundaryCloudSize; i++) {
        point.x = ((boundaryCloud->points[i].x - vehicleX) * cosVehicleYaw 
                + (boundaryCloud->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(boundaryCloud->points[i].x - vehicleX) * sinVehicleYaw 
                + (boundaryCloud->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = boundaryCloud->points[i].z;
        point.intensity = boundaryCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      int addedObstaclesSize = addedObstacles->points.size();
      for (int i = 0; i < addedObstaclesSize; i++) {
        point.x = ((addedObstacles->points[i].x - vehicleX) * cosVehicleYaw 
                + (addedObstacles->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(addedObstacles->points[i].x - vehicleX) * sinVehicleYaw 
                + (addedObstacles->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = addedObstacles->points[i].z;
        point.intensity = addedObstacles->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      float pathRange = adjacentRange;
      if (pathRangeBySpeed) pathRange = adjacentRange * joySpeed;
      if (pathRange < minPathRange) pathRange = minPathRange;
      float relativeGoalDis = adjacentRange;

      if (autonomyMode) {
        float relativeGoalX = ((goalX - vehicleX) * cosVehicleYaw + (goalY - vehicleY) * sinVehicleYaw);
        float relativeGoalY = (-(goalX - vehicleX) * sinVehicleYaw + (goalY - vehicleY) * cosVehicleYaw);

        relativeGoalDis = sqrt(relativeGoalX * relativeGoalX + relativeGoalY * relativeGoalY);
        joyDir = atan2(relativeGoalY, relativeGoalX) * 180 / PI;

        if (!twoWayDrive) {
          if (joyDir > 90.0) joyDir = 90.0;
          else if (joyDir < -90.0) joyDir = -90.0;
        }
      }

      bool footprintActive = useFootprintCollision && checkObstacle;
      if (useFootprintCollision) {
        if (!checkObstacle) {
          ROS_ERROR_THROTTLE(2.0, "Obstacle checking was switched off by the operator: footprint check is bypassed.");
        }
        // Keeps the memory up to date during an override as well.
        footprintPlanner.setObstacles(footprintObstacles(), max(pathScale, minPathScale));
        footprintPlanner.follower.max_speed = maxSpeed * joySpeed;
        if (movingObstacleSpeed > 0 && movingObstacleDodge) {
          footprintPlanner.movers = relativeMovingObstacles();
          footprintPlanner.mover_speed = max(0.5, min(maxSpeed * joySpeed, fabs(double(vehicleSpeedMeasured)) + 0.2));
        }
      }

      // The CMU prefilter must not reject paths for points dropped above.
      std::vector<char> strayPoint(plannerCloudCrop->points.size(), 0);
      if (footprintActive) {
        float offX, offY;
        bodyCenterOffset(offX, offY);
        for (size_t i = 0; i < strayPoint.size(); i++) {
          const auto& p = plannerCloudCrop->points[i];
          strayPoint[i] = p.intensity > obstacleHeightThre && (footprintPlanner.field().empty() ||
                          footprintPlanner.field().distance(p.x - offX, p.y - offY) > 0.2);
        }
      }

      std::vector<local_planner::Pose2> footprintResultPath;
      local_planner::MovingLimit movingLimit{-1, -1, -1};
      bool pathFound = false;
      float defPathScale = pathScale;
      if (pathScaleBySpeed) pathScale = defPathScale * joySpeed;
      if (pathScale < minPathScale) pathScale = minPathScale;

      // Original CMU rules, shared by both checkers.
      const auto directionAllowed = [&](int rotDir) {
        float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
        if (angDiff > 180.0) {
          angDiff = 360.0 - angDiff;
        }
        return !((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                 ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle));
      };
      const auto directionScore = [&](int rotDir, int pathID) {
        float dirDiff = fabs(joyDir - endDirPathList[pathID] - (10.0 * rotDir - 180.0));
        if (dirDiff > 360.0) {
          dirDiff -= 360.0;
        }
        if (dirDiff > 180.0) {
          dirDiff = 360.0 - dirDiff;
        }

        float rotDirW;
        if (rotDir < 18) rotDirW = fabs(fabs(rotDir - 9) + 1);
        else rotDirW = fabs(fabs(rotDir - 27) + 1);
        return float((1 - sqrt(sqrt(dirWeight * dirDiff))) * rotDirW * rotDirW * rotDirW * rotDirW);
      };
      const auto heightScore = [&](int i) {
        float penaltyScore = 1.0 - pathPenaltyList[i] / costHeightThre;
        if (penaltyScore < costScore) penaltyScore = costScore;
        return penaltyScore;
      };
      const auto pathScore = [&](int rotDir, int pathID) {
        return double(directionScore(rotDir, pathID) * heightScore(pathNum * rotDir + pathID));
      };

      while (pathScale >= minPathScale && pathRange >= minPathRange) {
        for (int i = 0; i < 36 * pathNum; i++) {
          clearPathList[i] = 0;
          pathPenaltyList[i] = 0;
        }
        for (int i = 0; i < 36 * groupNum; i++) {
          clearPathPerGroupScore[i] = 0;
        }

        float minObsAngCW = -180.0;
        float minObsAngCCW = 180.0;
        float diameter = sqrt(vehicleLength / 2.0 * vehicleLength / 2.0 + vehicleWidth / 2.0 * vehicleWidth / 2.0);
        float angOffset = atan2(vehicleWidth, vehicleLength) * 180.0 / PI;
        int plannerCloudCropSize = plannerCloudCrop->points.size();
        for (int i = 0; i < plannerCloudCropSize; i++) {
          if (strayPoint[i]) continue;
          float x = plannerCloudCrop->points[i].x / pathScale;
          float y = plannerCloudCrop->points[i].y / pathScale;
          float h = plannerCloudCrop->points[i].intensity;
          float dis = sqrt(x * x + y * y);

          if (dis < pathRange / pathScale && (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal) && checkObstacle) {
            for (int rotDir = 0; rotDir < 36; rotDir++) {
              float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
              float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
              if (angDiff > 180.0) {
                angDiff = 360.0 - angDiff;
              }
              if ((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                  ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle)) {
                continue;
              }

              float x2 = cos(rotAng) * x + sin(rotAng) * y;
              float y2 = -sin(rotAng) * x + cos(rotAng) * y;

              float scaleY = x2 / gridVoxelOffsetX + searchRadius / gridVoxelOffsetY 
                             * (gridVoxelOffsetX - x2) / gridVoxelOffsetX;

              int indX = int((gridVoxelOffsetX + gridVoxelSize / 2 - x2) / gridVoxelSize);
              int indY = int((gridVoxelOffsetY + gridVoxelSize / 2 - y2 / scaleY) / gridVoxelSize);
              if (indX >= 0 && indX < gridVoxelNumX && indY >= 0 && indY < gridVoxelNumY) {
                int ind = gridVoxelNumY * indX + indY;
                int blockedPathByVoxelNum = correspondences[ind].size();
                for (int j = 0; j < blockedPathByVoxelNum; j++) {
                  if (h > obstacleHeightThre || !useTerrainAnalysis) {
                    clearPathList[pathNum * rotDir + correspondences[ind][j]]++;
                  } else {
                    if (pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] < h && h > groundHeightThre) {
                      pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] = h;
                    }
                  }
                }
              }
            }
          }

          if (dis < diameter / pathScale && (fabs(x) > vehicleLength / pathScale / 2.0 || fabs(y) > vehicleWidth / pathScale / 2.0) && 
              (h > obstacleHeightThre || !useTerrainAnalysis) && checkRotObstacle) {
            float angObs = atan2(y, x) * 180.0 / PI;
            if (angObs > 0) {
              if (minObsAngCCW > angObs - angOffset) minObsAngCCW = angObs - angOffset;
              if (minObsAngCW < angObs + angOffset - 180.0) minObsAngCW = angObs + angOffset - 180.0;
            } else {
              if (minObsAngCW < angObs + angOffset) minObsAngCW = angObs + angOffset;
              if (minObsAngCCW > 180.0 + angObs - angOffset) minObsAngCCW = 180.0 + angObs - angOffset;
            }
          }
        }

        if (minObsAngCW > 0) minObsAngCW = 0;
        if (minObsAngCCW < 0) minObsAngCCW = 0;

        int selectedGroupID = -1;
        local_planner::FootprintPlanner::Result footprintResult;
        if (footprintActive) {
          // Rotation is checked with the swept safety footprint instead.
          minObsAngCW = -180.0;
          minObsAngCCW = 180.0;
          local_planner::FootprintPlanner::Query query;
          query.scale = pathScale;
          query.range = pathRange;
          query.goal_distance = relativeGoalDis;
          query.v = vehicleSpeedMeasured;
          query.w = vehicleYawRateMeasured;
          query.blocked = clearPathList;
          query.blocked_limit = pointPerPathThre;
          query.group_of = pathList;
          query.direction_ok = directionAllowed;
          query.score = pathScore;
          query.goal_direction = joyDir * PI / 180.0;
          // Low bumps only lower the score of a path: leave those to the scores too.
          query.direct_ok = [&]() {
            const float rot = (joyDir + 180.0) / 10.0;
            for (int rotDir : {int(floor(rot)) % 36, int(ceil(rot)) % 36}) {
              const int i = pathNum * rotDir + pathNum / 2;
              if (clearPathList[i] >= pointPerPathThre || pathPenaltyList[i] > 0) return false;
            }
            return true;
          };
          footprintResult = footprintPlanner.plan(query, footprintValid);
          if (footprintResult.group >= 0) selectedGroupID = groupNum * footprintResult.rotation + footprintResult.group;
        }

        for (int i = 0; i < 36 * pathNum && !footprintActive; i++) {
          int rotDir = int(i / pathNum);
          float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
          if (angDiff > 180.0) {
            angDiff = 360.0 - angDiff;
          }
          if ((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
              ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle)) {
            continue;
          }

          if (clearPathList[i] < pointPerPathThre) {
            float penaltyScore = heightScore(i);
            float score = directionScore(rotDir, i % pathNum) * penaltyScore;
            if (score > 0) {
              clearPathPerGroupScore[groupNum * rotDir + pathList[i % pathNum]] += score;
            }
          }
        }

        float maxScore = 0;
        for (int i = 0; i < 36 * groupNum && !footprintActive; i++) {
          int rotDir = int(i / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
          float rotDeg = 10.0 * rotDir;
          if (rotDeg > 180.0) rotDeg -= 360.0;
          if (maxScore < clearPathPerGroupScore[i] && ((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) || 
              (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) || !checkRotObstacle)) {
            maxScore = clearPathPerGroupScore[i];
            selectedGroupID = i;
          }
        }

        if (selectedGroupID >= 0) {
          int rotDir = int(selectedGroupID / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;

          selectedGroupID = selectedGroupID % groupNum;
          int selectedPathLength = startPaths[selectedGroupID]->points.size();
          path.poses.resize(selectedPathLength);
          for (int i = 0; i < selectedPathLength; i++) {
            float x = startPaths[selectedGroupID]->points[i].x;
            float y = startPaths[selectedGroupID]->points[i].y;
            float z = startPaths[selectedGroupID]->points[i].z;
            float dis = sqrt(x * x + y * y);

            if (dis <= pathRange / pathScale && dis <= relativeGoalDis / pathScale) {
              path.poses[i].pose.position.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
              path.poses[i].pose.position.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
              path.poses[i].pose.position.z = pathScale * z;
            } else {
              path.poses.resize(i);
              break;
            }
          }

          if (footprintActive) {
            // Publish exactly the poses that passed the final check.
            footprintResultPath = footprintResult.path;
            path.poses.resize(footprintResult.path.size());
            for (size_t i = 0; i < footprintResult.path.size(); i++) {
              path.poses[i].pose.position.x = footprintResult.path[i].x;
              path.poses[i].pose.position.y = footprintResult.path[i].y;
              path.poses[i].pose.position.z = 0;
            }
            // Read by pathFollower, which must drive the motion checked above.
            // orientation.w of the first pose carries the speed limit in m/s.
            if (!path.poses.empty()) {
              const double full = maxSpeed * joySpeed;
              path.poses[0].header.frame_id = footprintResult.turn_in_place ? "turn_in_place" : "";
              path.poses[0].pose.orientation.w = nearObstacleSpeed <= 0 ? full : local_planner::clearanceSpeed(
                  footprintPlanner.stats.clearance, nearObstacleDistance, nearObstacleSpeed, full);
              if (movingObstacleSpeed > 0) {
                movingLimit = movingObstacleLimit(footprintResult.path, full);
                double& limit = path.poses[0].pose.orientation.w;
                limit = min(limit, movingLimit.speed);
              }
            }
          }

          path.header.stamp = ros::Time().fromSec(odomTime);
          path.header.frame_id = "vehicle";
          pubPath.publish(path);

          #if PLOTPATHSET == 1
          freePaths->clear();
          for (int i = 0; i < 36 * pathNum; i++) {
            int rotDir = int(i / pathNum);
            float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
            float rotDeg = 10.0 * rotDir;
            if (rotDeg > 180.0) rotDeg -= 360.0;
            float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
            if (angDiff > 180.0) {
              angDiff = 360.0 - angDiff;
            }
            if ((angDiff > dirThre && !dirToVehicle) || (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) && fabs(joyDir) > 90.0 && dirToVehicle) || 
                !((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) || 
                (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) || !checkRotObstacle)) {
              continue;
            }

            if (clearPathList[i] < pointPerPathThre && (!footprintActive || footprintValid[i])) {
              int freePathLength = paths[i % pathNum]->points.size();
              for (int j = 0; j < freePathLength; j++) {
                point = paths[i % pathNum]->points[j];

                float x = point.x;
                float y = point.y;
                float z = point.z;

                float dis = sqrt(x * x + y * y);
                if (dis <= pathRange / pathScale && (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal)) {
                  point.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
                  point.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
                  point.z = pathScale * z;
                  point.intensity = 1.0;

                  freePaths->push_back(point);
                }
              }
            }
          }

          sensor_msgs::PointCloud2 freePaths2;
          pcl::toROSMsg(*freePaths, freePaths2);
          freePaths2.header.stamp = ros::Time().fromSec(odomTime);
          freePaths2.header.frame_id = "vehicle";
          pubFreePaths.publish(freePaths2);
          #endif
        }

        if (selectedGroupID < 0) {
          if (pathScale >= minPathScale + pathScaleStep) {
            pathScale -= pathScaleStep;
            pathRange = adjacentRange * pathScale / defPathScale;
          } else {
            // The paths are 3 m long at scale 1. A larger range checks the same
            // poses again, which took 0.3 s in front of a blocked passage.
            if (footprintActive) pathRange = min(pathRange, float(3.2 * pathScale));
            pathRange -= pathRangeStep;
          }
          // Everything is blocked so far: try the shortest paths right away
          // (they are free whenever any longer one is) and stop in time.
          if (footprintActive && pathRange > minPathRange &&
              (ros::WallTime::now() - computeStart).toSec() > 0.06) {
            while (pathScale >= minPathScale + pathScaleStep) pathScale -= pathScaleStep;
            pathRange = minPathRange;
          }
        } else {
          pathFound = true;
          break;
        }
      }
      pathScale = defPathScale;

      if (!pathFound) {
        path.poses.resize(1);
        path.poses[0].pose.position.x = 0;
        path.poses[0].pose.position.y = 0;
        path.poses[0].pose.position.z = 0;

        path.header.stamp = ros::Time().fromSec(odomTime);
        path.header.frame_id = "vehicle";
        pubPath.publish(path);

        #if PLOTPATHSET == 1
        freePaths->clear();
        sensor_msgs::PointCloud2 freePaths2;
        pcl::toROSMsg(*freePaths, freePaths2);
        freePaths2.header.stamp = ros::Time().fromSec(odomTime);
        freePaths2.header.frame_id = "vehicle";
        pubFreePaths.publish(freePaths2);
        #endif
      }

      if (useFootprintCollision) {
        const double computeTime = (ros::WallTime::now() - computeStart).toSec() * 1000.0;
        computeSum += computeTime;
        computeMax = max(computeMax, computeTime);
        computeNum++;
        const local_planner::FootprintPlanner::Stats& stats = footprintPlanner.stats;
        const bool poseSafe = footprintPlanner.currentPoseSafe();
        const char* state = !footprintActive ? "CHECK_OFF_BY_OPERATOR" : pathFound ? "SAFE" :
                            poseSafe ? "STOP_NO_SAFE_PATH" : "STOP_OBSTACLE_INSIDE_MARGIN";
        char text[400];
        snprintf(text, sizeof(text), "state=%s candidates=%d prefilter_rejected=%d footprint_rejected=%d valid=%d "
                 "groups_rejected=%d clearance=%.2f memory=%d compute_ms=%.1f", state, stats.candidates,
                 stats.prefilter_rejected, stats.footprint_rejected, stats.valid, stats.groups_rejected,
                 stats.clearance, int(obstacleMemory.size()), computeTime);
        std_msgs::String status;
        status.data = text;
        if (movingObstacleSpeed > 0) {
          snprintf(text, sizeof(text), " moving=%d moving_limit=%.2f meets_in=%.1f", int(movingObstacles.size()),
                   movingLimit.speed, movingLimit.time);
          status.data += text;
          if (movingLimit.id >= 0) ROS_INFO_THROTTLE(1.0, "localPlanner: moving obstacle meets the robot in %.1f s, speed limit %.2f m/s.",
                                                     movingLimit.time, movingLimit.speed);
        }
        pubStatus.publish(status);
        const double window = (ros::WallTime::now() - statTime).toSec();
        if (window > 5.0) {
          ROS_INFO("localPlanner %.1f Hz, compute mean %.1f max %.1f ms, %s", computeNum / window,
                   computeSum / computeNum, computeMax, status.data.c_str());
          statTime = ros::WallTime::now();
          computeSum = computeMax = 0;
          computeNum = 0;
        }

        if (publishFootprintMarkers && (ros::WallTime::now() - markerTime).toSec() > 0.19) {
          markerTime = ros::WallTime::now();
          const bool safe = pathFound && footprintActive;
          visualization_msgs::Marker body = footprintMarker("robot", visualization_msgs::Marker::LINE_LIST, 0.2, 0.6, 1.0, 0.04);
          addOutline(body, {0, 0, 0}, 0);
          pubFootprint.publish(body);
          visualization_msgs::Marker safety = footprintMarker("safety", visualization_msgs::Marker::LINE_LIST, safe ? 0 : 1, safe ? 1 : 0, 0, 0.04);
          addOutline(safety, {0, 0, 0}, footprintSafetyMargin);
          if (footprintSafetyMargin > 0) pubSafety.publish(safety);
          visualization_msgs::Marker swept = footprintMarker("swept", visualization_msgs::Marker::LINE_LIST, 0.2, 0.9, 0.4, 0.02);
          if (safe && footprintResultPath.size() > 0) {
            for (size_t i = 0; i < footprintResultPath.size(); i += 20) addOutline(swept, footprintResultPath[i], footprintSafetyMargin);
            addOutline(swept, footprintResultPath.back(), footprintSafetyMargin);
          } else {
            swept.action = visualization_msgs::Marker::DELETE;
          }
          pubSwept.publish(swept);
          visualization_msgs::Marker hits = footprintMarker("collision", visualization_msgs::Marker::POINTS, 1.0, 0.1, 0.1, 0.08);
          if (pubCollision.getNumSubscribers() > 0) {
            float offX, offY;
            bodyCenterOffset(offX, offY);
            for (const auto& o : footprintPlanner.collisionPoints(1000)) {
              geometry_msgs::Point p;
              p.x = o.x + offX;
              p.y = o.y + offY;
              p.z = -sensorHeight + 0.2;
              hits.points.push_back(p);
            }
          }
          if (hits.points.empty()) hits.action = visualization_msgs::Marker::DELETE;
          pubCollision.publish(hits);
        }
      }

      /*sensor_msgs::PointCloud2 plannerCloud2;
      pcl::toROSMsg(*plannerCloudCrop, plannerCloud2);
      plannerCloud2.header.stamp = ros::Time().fromSec(odomTime);
      plannerCloud2.header.frame_id = "vehicle";
      pubLaserCloud.publish(plannerCloud2);*/
    }

    status = ros::ok();
    rate.sleep();
  }

  return 0;
}
