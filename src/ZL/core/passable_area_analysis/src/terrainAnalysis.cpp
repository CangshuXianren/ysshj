#include <math.h>
#include <ros/ros.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Joy.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>

#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>

using namespace std;

const double PI = 3.1415926;

double scanVoxelSize = 0.05; // 点云下采样
double decayTime = 2.0; // 点云时间差阈值（大于该值不处理）
double noDecayDis = 4.0; // 点云距离阈值（小于该值时不考虑时间差）
double clearingDis = 8.0; // 点云有效范围
bool clearingCloud = false;
bool useSorting = true;
double quantileZ = 0.25; // 考虑地面附近高程最小值会改变
bool considerDrop = false; // 是否考虑负障碍
bool limitGroundLift = false;
double maxGroundLift = 0.15;
bool clearDyObs = false;
double minDyObsDis = 0.3;
double minDyObsAngle = 0;
double minDyObsRelZ = -0.5;
double absDyObsRelZThre = 0.2;
double minDyObsVFOV = -16.0;
double maxDyObsVFOV = 16.0;
int minDyObsPointNum = 1;
bool noDataObstacle = false;
int noDataBlockSkipNum = 0;
int minBlockPointNum = 10; // 计算有效高程的最小点云数量
double vehicleHeight = 1.5; // 车辆的高度
int voxelPointUpdateThre = 100; // 需要处理的体素网格点云数量最小值
double voxelTimeUpdateThre = 2.0; // 更新体素网格时间阈值
double minRelZ = -1.5; // 点云处理的最小高度
double maxRelZ = 0.2; // 点云处理的最大高度
double disRatioZ = 0.2; // 点云处理的高度与距离的比例

// terrain voxel parameters
float terrainVoxelSize = 1.0; // 地形体素分辨率
int terrainVoxelShiftX = 0; // 地形中心与车体的x偏移量
int terrainVoxelShiftY = 0; // 地形中心与车体的y偏移量
const int terrainVoxelWidth = 21; // 分析正方形待分析地形的边长
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;
const int terrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;

// planar voxel parameters
float planarVoxelSize = 0.2; // 平面分辨率
const int planarVoxelWidth = 51; // 平面宽度
int planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;
const int planarVoxelNum = planarVoxelWidth * planarVoxelWidth;

// 体素的索引排列是先从y轴往上，然后再从x轴往右
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>()); // 回调时暂时储存数据
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>()); // 当前范围内点云
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>()); // 当前降采样点云
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>()); // 车周围5个格的点云
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudElev(new pcl::PointCloud<pcl::PointXYZI>()); // 最终的输出地形点云
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloud[terrainVoxelNum]; // 排列后当前处理点云
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudLabeled(new pcl::PointCloud<pcl::PointXYZI>()); // 带标签的新点云
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudLabeledAll(new pcl::PointCloud<pcl::PointXYZI>()); // 用于累计所有帧标签点云
ros::Publisher pubLabeledCloud; // 新加话题Publisher全局声明

int terrainVoxelUpdateNum[terrainVoxelNum] = {0};
float terrainVoxelUpdateTime[terrainVoxelNum] = {0};
float planarVoxelElev[planarVoxelNum] = {0}; // 附近3x3块内各个点云高程的最小值
int planarVoxelEdge[planarVoxelNum] = {0};
int planarVoxelDyObs[planarVoxelNum] = {0}; // 动态障碍物计数
vector<float> planarPointElev[planarVoxelNum]; //terrainCloud中每个点为中心的3x3区域内各个点的高程

double laserCloudTime = 0;
bool newlaserCloud = false; // 每次循环是否收到点云

double systemInitTime = 0;
bool systemInited = false;
int noDataInited = 0;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;
float vehicleXRec = 0, vehicleYRec = 0;

float sinVehicleRoll = 0, cosVehicleRoll = 0;
float sinVehiclePitch = 0, cosVehiclePitch = 0;
float sinVehicleYaw = 0, cosVehicleYaw = 0;

pcl::VoxelGrid<pcl::PointXYZI> downSizeFilter;


/**
 * @brief 处理里程计数据回调函数
 * 
 * 该函数用于处理订阅到的里程计数据，提取车辆的位置和姿态信息，并进行必要的计算和初始化。
 * 
 * @param odom 里程计数据指针，包含车辆的位置和姿态信息
 */
void odometryHandler(const nav_msgs::Odometry::ConstPtr &odom) {
  // 声明变量用于存储车辆的滚动、俯仰和偏航角度
  double roll, pitch, yaw;
  // 从里程计数据中获取四元数表示的姿态
  geometry_msgs::Quaternion geoQuat = odom->pose.pose.orientation;
  // 将四元数转换为滚动、俯仰和偏航角度
  tf::Matrix3x3(tf::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w))
      .getRPY(roll, pitch, yaw);

  // 更新车辆的姿态信息
  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  // 更新车辆的位置信息
  vehicleX = odom->pose.pose.position.x;
  vehicleY = odom->pose.pose.position.y;
  vehicleZ = odom->pose.pose.position.z;

  // 计算并更新车辆姿态的正弦和余弦值
  sinVehicleRoll = sin(vehicleRoll);
  cosVehicleRoll = cos(vehicleRoll);
  sinVehiclePitch = sin(vehiclePitch);
  cosVehiclePitch = cos(vehiclePitch);
  sinVehicleYaw = sin(vehicleYaw);
  cosVehicleYaw = cos(vehicleYaw);

  // 初始化数据记录变量
  if (noDataInited == 0) {
    vehicleXRec = vehicleX;
    vehicleYRec = vehicleY;
    noDataInited = 1;
  }
  // 检查车辆是否移动了足够远的距离
  if (noDataInited == 1) {
    float dis = sqrt((vehicleX - vehicleXRec) * (vehicleX - vehicleXRec) +
                     (vehicleY - vehicleYRec) * (vehicleY - vehicleYRec));
    if (dis >= noDecayDis)
      noDataInited = 2;
  }
}

/**
 * @brief 激光云数据处理回调函数
 * 
 * 该函数主要用于处理接收到的激光雷达点云数据。它首先更新激光云的时间戳，
 * 然后根据系统是否已初始化来设置初始化时间并标记系统为已初始化。
 * 接着，它将接收到的激光雷达点云数据转换为所需的点云格式，并进行数据裁剪，
 * 将符合条件的点云数据存储在裁剪后的激光云数据结构中。
 * 
 * @param laserCloud2 指向激光雷达点云数据的常量指针，包含传感器数据
 */
void laserCloudHandler(const sensor_msgs::PointCloud2ConstPtr &laserCloud2) {
  // 更新激光云的时间戳
  laserCloudTime = laserCloud2->header.stamp.toSec();

  // 检查系统是否已初始化，如果未初始化，则进行初始化
  if (!systemInited) {
    systemInitTime = laserCloudTime;
    systemInited = true;
  }

  // 清空激光云数据结构，准备存储新的点云数据
  laserCloud->clear();
  // 将ROS消息格式的点云数据转换为PCL格式
  pcl::fromROSMsg(*laserCloud2, *laserCloud);

  // 定义一个PCL点结构，用于存储点云中的点
  pcl::PointXYZI point;
  // 清空裁剪后的激光云数据结构，准备存储裁剪后的点云数据
  laserCloudCrop->clear();
  // 获取激光云中点的数量
  int laserCloudSize = laserCloud->points.size();
  // 遍历激光云中的每个点
  for (int i = 0; i < laserCloudSize; i++) {
    point = laserCloud->points[i];

    float pointX = point.x;
    float pointY = point.y;
    float pointZ = point.z;

    // 计算点到车辆中心的水平距离
    float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) +
                     (pointY - vehicleY) * (pointY - vehicleY));
    // 根据高度和水平距离筛选符合条件的点
    if (pointZ - vehicleZ > minRelZ - disRatioZ * dis &&
        pointZ - vehicleZ < maxRelZ + disRatioZ * dis &&
        dis < terrainVoxelSize * (terrainVoxelHalfWidth + 1)) {
      point.x = pointX;
      point.y = pointY;
      point.z = pointZ;
      // 设置点的强度值为时间戳
      point.intensity = laserCloudTime - systemInitTime;
      // 将符合条件的点添加到裁剪后的激光云数据结构中
      laserCloudCrop->push_back(point);
    }
  }

  // 标记有新的激光云数据可用
  newlaserCloud = true;
}

// joystick callback function
void joystickHandler(const sensor_msgs::Joy::ConstPtr &joy) {
  if (joy->buttons[5] > 0.5) {
    noDataInited = 0;
    clearingCloud = true;
  }
}

// cloud clearing callback function
void clearingHandler(const std_msgs::Float32::ConstPtr &dis) {
  noDataInited = 0;
  clearingDis = dis->data;
  clearingCloud = true;
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "terrainAnalysis");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate = ros::NodeHandle("~");

  nhPrivate.getParam("scanVoxelSize", scanVoxelSize);
  nhPrivate.getParam("decayTime", decayTime);
  nhPrivate.getParam("noDecayDis", noDecayDis);
  nhPrivate.getParam("clearingDis", clearingDis);
  nhPrivate.getParam("useSorting", useSorting);
  nhPrivate.getParam("quantileZ", quantileZ);
  nhPrivate.getParam("considerDrop", considerDrop);
  nhPrivate.getParam("limitGroundLift", limitGroundLift);
  nhPrivate.getParam("maxGroundLift", maxGroundLift);
  nhPrivate.getParam("clearDyObs", clearDyObs);
  nhPrivate.getParam("minDyObsDis", minDyObsDis);
  nhPrivate.getParam("minDyObsAngle", minDyObsAngle);
  nhPrivate.getParam("minDyObsRelZ", minDyObsRelZ);
  nhPrivate.getParam("absDyObsRelZThre", absDyObsRelZThre);
  nhPrivate.getParam("minDyObsVFOV", minDyObsVFOV);
  nhPrivate.getParam("maxDyObsVFOV", maxDyObsVFOV);
  nhPrivate.getParam("minDyObsPointNum", minDyObsPointNum);
  nhPrivate.getParam("noDataObstacle", noDataObstacle);
  nhPrivate.getParam("noDataBlockSkipNum", noDataBlockSkipNum);
  nhPrivate.getParam("minBlockPointNum", minBlockPointNum);
  nhPrivate.getParam("vehicleHeight", vehicleHeight);
  nhPrivate.getParam("voxelPointUpdateThre", voxelPointUpdateThre);
  nhPrivate.getParam("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nhPrivate.getParam("minRelZ", minRelZ);
  nhPrivate.getParam("maxRelZ", maxRelZ);
  nhPrivate.getParam("disRatioZ", disRatioZ);

  ros::Subscriber subOdometry =
      nh.subscribe<nav_msgs::Odometry>("/state_estimation", 5, odometryHandler);

  ros::Subscriber subLaserCloud = nh.subscribe<sensor_msgs::PointCloud2>(
      "/registered_scan", 5, laserCloudHandler);

  ros::Subscriber subJoystick =
      nh.subscribe<sensor_msgs::Joy>("/joy", 5, joystickHandler);

  ros::Subscriber subClearing =
      nh.subscribe<std_msgs::Float32>("/map_clearing", 5, clearingHandler);

  ros::Publisher pubLaserCloud =
      nh.advertise<sensor_msgs::PointCloud2>("/terrain_map", 2);
  // 添加新点云发布器
  pubLabeledCloud = nh.advertise<sensor_msgs::PointCloud2>("terrain_map_labeled", 2);

  for (int i = 0; i < terrainVoxelNum; i++) {
    terrainVoxelCloud[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }

  downSizeFilter.setLeafSize(scanVoxelSize, scanVoxelSize, scanVoxelSize);

  ros::Rate rate(100);
  bool status = ros::ok();
  while (status) {
    ros::spinOnce();

    if (newlaserCloud) {
      newlaserCloud = false;

      // 计算地形体素的中心位置，基于体素大小和偏移量
      float terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      float terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;

      // 当车辆的X坐标减去地形体素的X中心坐标小于-terrainVoxelSize时，表示需要将地形体素向左滚动
      while (vehicleX - terrainVoxelCenX < -terrainVoxelSize) {
        // 遍历每一行体素在Y方向上
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          // 获取最后一列体素的点云指针
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) +
                                indY];
          // 将体素在X方向上向右移动，使第一列为空
          for (int indX = terrainVoxelWidth - 1; indX >= 1; indX--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * (indX - 1) + indY];
          }
          // 将最后一列体素的点云移动到第一列，并清空其内容以准备新数据
          terrainVoxelCloud[indY] = terrainVoxelCloudPtr;
          terrainVoxelCloud[indY]->clear();
        }
        // 减小X方向上的偏移量，为下一次循环做准备
        terrainVoxelShiftX--;
        // 根据更新后的偏移量重新计算地形体素的X中心坐标
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleX - terrainVoxelCenX > terrainVoxelSize) {
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[indY];
          for (int indX = 0; indX < terrainVoxelWidth - 1; indX++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * (indX + 1) + indY];
          }
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) +
                            indY] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY]
              ->clear();
        }
        terrainVoxelShiftX++;
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleY - terrainVoxelCenY < -terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * indX +
                                (terrainVoxelWidth - 1)];
          for (int indY = terrainVoxelWidth - 1; indY >= 1; indY--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * indX + (indY - 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX]->clear();
        }
        terrainVoxelShiftY--;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      while (vehicleY - terrainVoxelCenY > terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * indX];
          for (int indY = 0; indY < terrainVoxelWidth - 1; indY++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * indX + (indY + 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX +
                            (terrainVoxelWidth - 1)] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)]
              ->clear();
        }
        terrainVoxelShiftY++;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      // stack registered laser scans
      pcl::PointXYZI point;
      int laserCloudCropSize = laserCloudCrop->points.size();
      for (int i = 0; i < laserCloudCropSize; i++) {
        point = laserCloudCrop->points[i];

        int indX = int((point.x - vehicleX + terrainVoxelSize / 2) /
                       terrainVoxelSize) +
                   terrainVoxelHalfWidth;
        int indY = int((point.y - vehicleY + terrainVoxelSize / 2) /
                       terrainVoxelSize) +
                   terrainVoxelHalfWidth;

        if (point.x - vehicleX + terrainVoxelSize / 2 < 0)
          indX--;
        if (point.y - vehicleY + terrainVoxelSize / 2 < 0)
          indY--;

        if (indX >= 0 && indX < terrainVoxelWidth && indY >= 0 &&
            indY < terrainVoxelWidth) {
          terrainVoxelCloud[terrainVoxelWidth * indX + indY]->push_back(point);
          terrainVoxelUpdateNum[terrainVoxelWidth * indX + indY]++;
        }
      }

      for (int ind = 0; ind < terrainVoxelNum; ind++) {
        if (terrainVoxelUpdateNum[ind] >= voxelPointUpdateThre ||
            laserCloudTime - systemInitTime - terrainVoxelUpdateTime[ind] >=
                voxelTimeUpdateThre ||
            clearingCloud) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[ind];

          laserCloudDwz->clear();
          downSizeFilter.setInputCloud(terrainVoxelCloudPtr);
          downSizeFilter.filter(*laserCloudDwz);

          // 感觉没用，如果没用之后删掉
          terrainVoxelCloudPtr->clear();
          int laserCloudDwzSize = laserCloudDwz->points.size();
          for (int i = 0; i < laserCloudDwzSize; i++) {
            point = laserCloudDwz->points[i];
            float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                             (point.y - vehicleY) * (point.y - vehicleY));
            if (point.z - vehicleZ > minRelZ - disRatioZ * dis &&
                point.z - vehicleZ < maxRelZ + disRatioZ * dis &&
                (laserCloudTime - systemInitTime - point.intensity <
                     decayTime ||
                 dis < noDecayDis) &&
                !(dis < clearingDis && clearingCloud)) {
              terrainVoxelCloudPtr->push_back(point);
            }
          }

          terrainVoxelUpdateNum[ind] = 0;
          terrainVoxelUpdateTime[ind] = laserCloudTime - systemInitTime;
        }
      }

      terrainCloud->clear();
      for (int indX = terrainVoxelHalfWidth - 5;
           indX <= terrainVoxelHalfWidth + 5; indX++) {
        for (int indY = terrainVoxelHalfWidth - 5;
             indY <= terrainVoxelHalfWidth + 5; indY++) {
          *terrainCloud += *terrainVoxelCloud[terrainVoxelWidth * indX + indY];
        }
      }

      // estimate ground and compute elevation for each point
      for (int i = 0; i < planarVoxelNum; i++) {
        planarVoxelElev[i] = 0;
        planarVoxelEdge[i] = 0;
        planarVoxelDyObs[i] = 0;
        planarPointElev[i].clear();
      }

      int terrainCloudSize = terrainCloud->points.size();
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];

        int indX =
            int((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
            planarVoxelHalfWidth;
        int indY =
            int((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
            planarVoxelHalfWidth;

        if (point.x - vehicleX + planarVoxelSize / 2 < 0)
          indX--;
        if (point.y - vehicleY + planarVoxelSize / 2 < 0)
          indY--;

        // 接下来便分割地面并计算每一个点的高程信息。这里又重新创建了一个二维数组用于存放平面点高程，存入的方法和之前一样，不过分辨率从1变成了0.2。除此之外，每一个点云不只放在同一个网格中，而是复制到一个3*3的邻域。
        if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ) {
          for (int dX = -1; dX <= 1; dX++) {
            for (int dY = -1; dY <= 1; dY++) {
              if (indX + dX >= 0 && indX + dX < planarVoxelWidth &&
                  indY + dY >= 0 && indY + dY < planarVoxelWidth) {
                planarPointElev[planarVoxelWidth * (indX + dX) + indY + dY]
                    .push_back(point.z);
              }
            }
          }
        }

        if (clearDyObs) {
          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            float pointX1 = point.x - vehicleX;
            float pointY1 = point.y - vehicleY;
            float pointZ1 = point.z - vehicleZ;

            float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
            if (dis1 > minDyObsDis) {
              // 计算点相对于动态障碍物的仰角
              float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / PI;
              if (angle1 > minDyObsAngle) { // 如果仰角大于最小仰角阈值
                // 将点从车辆坐标系转换到世界坐标系，步骤1： yaw旋转
                float pointX2 =
                    pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
                float pointY2 =
                    -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
                float pointZ2 = pointZ1;

                // 世界坐标系中的点进行pitch旋转
                float pointX3 =
                    pointX2 * cosVehiclePitch - pointZ2 * sinVehiclePitch;
                float pointY3 = pointY2;
                float pointZ3 =
                    pointX2 * sinVehiclePitch + pointZ2 * cosVehiclePitch;

                // 世界坐标系中的点进行roll旋转
                float pointX4 = pointX3;
                float pointY4 =
                    pointY3 * cosVehicleRoll + pointZ3 * sinVehicleRoll;
                float pointZ4 =
                    -pointY3 * sinVehicleRoll + pointZ3 * cosVehicleRoll;

                // 计算变换后点的水平距离和仰角
                float dis4 = sqrt(pointX4 * pointX4 + pointY4 * pointY4);
                float angle4 = atan2(pointZ4, dis4) * 180.0 / PI;

                // 检查仰角是否在动态障碍物的垂直视场范围内，或点是否在绝对高度阈值内
                if (angle4 > minDyObsVFOV && angle4 < maxDyObsVFOV || fabs(pointZ4) < absDyObsRelZThre) {
                  // 如果在视场范围内或高度合适，增加该体素的动态障碍物计数
                  planarVoxelDyObs[planarVoxelWidth * indX + indY]++;
                }
              }
            } else { // 如果点的垂直距离小于最小垂直距离阈值，直接增加该体素的动态障碍物计数
              planarVoxelDyObs[planarVoxelWidth * indX + indY] +=
                  minDyObsPointNum;
            }
          }
        }
      }

      // 如果clearDyObs标志被设置为true，则执行动态障碍物清除操作
      if (clearDyObs) {
        // 遍历裁剪后的激光雷达点云中的每一个点
        for (int i = 0; i < laserCloudCropSize; i++) {
          point = laserCloudCrop->points[i];

          // 计算当前点在平面网格中的索引位置
          int indX = int((point.x - vehicleX + planarVoxelSize / 2) /
                      planarVoxelSize) +
                    planarVoxelHalfWidth;
          int indY = int((point.y - vehicleY + planarVoxelSize / 2) /
                      planarVoxelSize) +
                    planarVoxelHalfWidth;

          // 对索引进行边界检查和修正
          if (point.x - vehicleX + planarVoxelSize / 2 < 0)
            indX--;
          if (point.y - vehicleY + planarVoxelSize / 2 < 0)
            indY--;

          // 确保索引在有效范围内
          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            // 计算当前点相对于车辆坐标系原点的坐标
            float pointX1 = point.x - vehicleX;
            float pointY1 = point.y - vehicleY;
            float pointZ1 = point.z - vehicleZ;

            // 计算当前点到车辆的水平距离和仰角
            float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
            float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / PI;
            // 如果当前点的仰角大于设定的最小动态障碍物角度，则清除该点对应的网格中的动态障碍物标记
            if (angle1 > minDyObsAngle) {
              planarVoxelDyObs[planarVoxelWidth * indX + indY] = 0;
            }
          }
        }
      }

      // 根据是否使用排序方法来处理平面体素的高程数据
      if (useSorting) {
        // 使用排序方法处理每个平面体素的点云高程数据
        for (int i = 0; i < planarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          // 确保当前体素有点云数据
          if (planarPointElevSize > 0) {
            // 对点云高程数据进行排序
            sort(planarPointElev[i].begin(), planarPointElev[i].end());

            // 计算所需分位数的索引
            int quantileID = int(quantileZ * planarPointElevSize);
            // 确保分位数索引在有效范围内
            if (quantileID < 0)
              quantileID = 0;
            else if (quantileID >= planarPointElevSize)
              quantileID = planarPointElevSize - 1;

            // 根据分位数和最大地面提升限制来确定体素的高程
            if (planarPointElev[i][quantileID] >
                    planarPointElev[i][0] + maxGroundLift &&
                limitGroundLift) {
              planarVoxelElev[i] = planarPointElev[i][0] + maxGroundLift;
            } else {
              planarVoxelElev[i] = planarPointElev[i][quantileID];
            }
          }
        }
      } else {
        // 不使用排序方法，直接寻找每个平面体素的最低点云高程
        for (int i = 0; i < planarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          // 确保当前体素有点云数据
          if (planarPointElevSize > 0) {
            float minZ = 1000.0;
            int minID = -1;
            // 寻找最低点云高程
            for (int j = 0; j < planarPointElevSize; j++) {
              if (planarPointElev[i][j] < minZ) {
                minZ = planarPointElev[i][j];
                minID = j;
              }
            }

            // 设置体素的高程为找到的最低点云高程
            if (minID != -1) {
              planarVoxelElev[i] = planarPointElev[i][minID];
            }
          }
        }
      }


      // 之前所做的工作都是为了点云分割，主要是用于地面分割的点云 terrainCloud ，和高程信息 planarVoxelElev ，下面才开始真正的对地面和障碍物进行分割。首先和存入到体素网格的思想一样，将点云信息和高程信息通过索引对应起来。
      terrainCloudElev->clear();
      int terrainCloudElevSize = 0;
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];
        if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ) {
          int indX = int((point.x - vehicleX + planarVoxelSize / 2) /
                         planarVoxelSize) +
                     planarVoxelHalfWidth;
          int indY = int((point.y - vehicleY + planarVoxelSize / 2) /
                         planarVoxelSize) +
                     planarVoxelHalfWidth;

          if (point.x - vehicleX + planarVoxelSize / 2 < 0)
            indX--;
          if (point.y - vehicleY + planarVoxelSize / 2 < 0)
            indY--;

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            if (planarVoxelDyObs[planarVoxelWidth * indX + indY] <
                    minDyObsPointNum ||
                !clearDyObs) {
              float disZ =
                  point.z - planarVoxelElev[planarVoxelWidth * indX + indY];
              if (considerDrop)
                disZ = fabs(disZ);
                int planarPointElevSize =
                  planarPointElev[planarVoxelWidth * indX + indY].size();
              // 如果当前点云的高程比附近最小值大，小于车辆的高度，并且计算高程时的点云数量也足够多，就把当前点云放入到地形高程点云中。其中点云的强度为一个相对的高度。
              if (disZ >= 0 && disZ < vehicleHeight &&
                  planarPointElevSize >= minBlockPointNum) {
                terrainCloudElev->push_back(point);
                terrainCloudElev->points[terrainCloudElevSize].intensity = disZ;

                terrainCloudElevSize++;
              }
            }
          }
        }
      }

      if (noDataObstacle && noDataInited == 2) {
        for (int i = 0; i < planarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          if (planarPointElevSize < minBlockPointNum) {
            planarVoxelEdge[i] = 1;
          }
        }

        for (int noDataBlockSkipCount = 0;
             noDataBlockSkipCount < noDataBlockSkipNum;
             noDataBlockSkipCount++) {
          for (int i = 0; i < planarVoxelNum; i++) {
            if (planarVoxelEdge[i] >= 1) {
              int indX = int(i / planarVoxelWidth);
              int indY = i % planarVoxelWidth;
              bool edgeVoxel = false;
              for (int dX = -1; dX <= 1; dX++) {
                for (int dY = -1; dY <= 1; dY++) {
                  if (indX + dX >= 0 && indX + dX < planarVoxelWidth &&
                      indY + dY >= 0 && indY + dY < planarVoxelWidth) {
                    if (planarVoxelEdge[planarVoxelWidth * (indX + dX) + indY +
                                        dY] < planarVoxelEdge[i]) {
                      edgeVoxel = true;
                    }
                  }
                }
              }

              if (!edgeVoxel)
                planarVoxelEdge[i]++;
            }
          }
        }

        for (int i = 0; i < planarVoxelNum; i++) {
          if (planarVoxelEdge[i] > noDataBlockSkipNum) {
            int indX = int(i / planarVoxelWidth);
            int indY = i % planarVoxelWidth;

            point.x =
                planarVoxelSize * (indX - planarVoxelHalfWidth) + vehicleX;
            point.y =
                planarVoxelSize * (indY - planarVoxelHalfWidth) + vehicleY;
            point.z = vehicleZ;
            point.intensity = vehicleHeight;

            point.x -= planarVoxelSize / 4.0;
            point.y -= planarVoxelSize / 4.0;
            terrainCloudElev->push_back(point);

            point.x += planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);

            point.y += planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);

            point.x -= planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);
          }
        }
      }

      clearingCloud = false;

      // 在循环内地面/非地面点打标签并填充到新cloud
      terrainCloudLabeled->clear();
      for (int i = 0; i < terrainCloudSize; i++) {
          point = terrainCloud->points[i];
          int indX = int((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) + planarVoxelHalfWidth;
          int indY = int((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) + planarVoxelHalfWidth;
          if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
          if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;
          bool is_ground = false;
          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
              if (!planarPointElev[planarVoxelWidth * indX + indY].empty()) {
                  float min_z = *std::min_element(planarPointElev[planarVoxelWidth * indX + indY].begin(), planarPointElev[planarVoxelWidth * indX + indY].end());
                  if (fabs(point.z - min_z) < 0.15) is_ground = true; // 阈值可调
              }
          }
          if (is_ground) point.intensity = 0;
          else point.intensity = 1;
          terrainCloudLabeled->push_back(point);
      }
      // 累加当前帧点云到总点云（累计模式）
      *terrainCloudLabeledAll += *terrainCloudLabeled;
      // 发布新标签点云
      sensor_msgs::PointCloud2 labeledCloud2;
      pcl::toROSMsg(*terrainCloudLabeled, labeledCloud2);
      labeledCloud2.header.stamp = ros::Time().fromSec(laserCloudTime);
      labeledCloud2.header.frame_id = "map";
      pubLabeledCloud.publish(labeledCloud2);

      // publish points with elevation
      sensor_msgs::PointCloud2 terrainCloud2;
      pcl::toROSMsg(*terrainCloudElev, terrainCloud2);
      terrainCloud2.header.stamp = ros::Time().fromSec(laserCloudTime);
      terrainCloud2.header.frame_id = "map";
      pubLaserCloud.publish(terrainCloud2);
    }

    status = ros::ok();
    rate.sleep();
  }

  // 主循环正常退出后保存（return前）
  // 创建ground_segs文件夹（如果不存在）
  struct stat st = {0};
  std::string dir = "../ground_segs";
  if (stat(dir.c_str(), &st) == -1) {
      mkdir(dir.c_str(), 0755);
  }
  std::string save_path = dir + "/terrain_map_labeled.pcd";

  // patch: 自动判断是否需要降采样
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_to_save(new pcl::PointCloud<pcl::PointXYZI>());
  size_t max_point_limit = 10000000; // 1千万点（可根据需求调整）
  if(terrainCloudLabeledAll->size() > max_point_limit) {
      std::cout << "点数超过 " << max_point_limit << "，自动降采样中...\n";
      pcl::VoxelGrid<pcl::PointXYZI> downFilter4Save;
      downFilter4Save.setLeafSize(0.1f, 0.1f, 0.1f); // 体素边长可酌情设置
      downFilter4Save.setInputCloud(terrainCloudLabeledAll);
      downFilter4Save.filter(*cloud_to_save);
      std::cout << "降采样后点数: " << cloud_to_save->size() << "\n";
  } else {
      *cloud_to_save = *terrainCloudLabeledAll;
  }
  pcl::io::savePCDFileBinary(save_path, *cloud_to_save);
  std::cout << "累计标签点云保存完成，文件: " << save_path << " 点数: " << cloud_to_save->size() << std::endl;

  return 0;
}
