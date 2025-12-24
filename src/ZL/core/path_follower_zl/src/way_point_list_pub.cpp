#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include "ros/ros.h"

#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>

#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <std_msgs/Bool.h>
#include <common_private_msgs/GoalSet.h>
#include <common_private_msgs/GoalSetList.h>

using namespace std;

pcl::PointCloud<pcl::PointXYZ>::Ptr laserCloudIn(new pcl::PointCloud<pcl::PointXYZ>());
pcl::PointCloud<pcl::PointXYZ>::Ptr laserCLoudInSensorFrame(new pcl::PointCloud<pcl::PointXYZ>());

double robotX = 0;
double robotY = 0;
double robotZ = 0;
double roll = 0;
double pitch = 0;
double yaw = 0;

float distance_thrs=0.3;

bool newTransformToMap = false;

std::string antname;

nav_msgs::Odometry odometryIn;
ros::Publisher *pubOdometryPointer = NULL;
// ros::Publisher *wps_pub_pointer=NULL;
// ros::Publisher *exp_single_pointer=NULL;

tf::StampedTransform transformToMap;
tf::TransformBroadcaster *tfBroadcasterPointer = NULL;

int waypoint_num_;

double waypoints_[50][3];
std::vector<Eigen::Vector3d> wps_;
std::vector<bool> wps_pubed_;

void WpsCbk(const common_private_msgs::GoalSetConstPtr & msg)
{
    // if (!is_ready || !has_odom)
    //     return;
      geometry_msgs::PointStamped point;
      point.header.stamp = ros::Time::now();
      point.header.frame_id = "map";
      point.point.x = msg->goal[0];
      point.point.y = msg->goal[1];
      point.point.z = robotZ;
      pubOdometryPointer->publish(point);
    return;
}

void WpsListCbk(const common_private_msgs::GoalSetListConstPtr& msg)
{
    wps_.clear();
    wps_.resize(msg->target_list.size());
    waypoint_num_=wps_.size();
    wps_pubed_.clear();
    wps_pubed_.resize(msg->target_list.size(), false);
    for (int i=0; i<msg->target_list.size(); i++)
    {
        Eigen::Vector3d goal;
        goal[0]=msg->target_list[i].goal[0];
        goal[1]=msg->target_list[i].goal[1];
        goal[2]=0;
        std::cout<<"point"<<i<<": x="<<goal[0]<<" y="<<goal[1]<<std::endl;
        wps_[i]=goal;
    }

    //std::reverse(wps_.begin(), wps_.end());
    return;
}

void OdometryHandler(const nav_msgs::Odometry::ConstPtr& odometry)
{
  odometryIn=*odometry;
  // 订阅1车的位置，一旦接近，发布下一个点
  robotX = odometry->pose.pose.position.x;
  robotY = odometry->pose.pose.position.y;
  robotZ = odometry->pose.pose.position.z;

  // 判断目前已经行进到了哪个点，找到wps_pubed中第一个false的点，记录其位置
  for (int i = 0; i < waypoint_num_; i++)
  {
    if (!wps_pubed_[i])
    {
      geometry_msgs::PointStamped point;
      point.header.stamp = ros::Time::now();
      point.header.frame_id = "map";
      point.point.x = wps_[i][0];
      point.point.y = wps_[i][1];
      point.point.z = robotZ;
      std::cout<<point.point.x<<point.point.y<<std::endl;
      pubOdometryPointer->publish(point);

      double distance = sqrt(pow(robotX - wps_[i](0), 2) + pow(robotY - wps_[i](1), 2));
      if (distance < distance_thrs)
      {
        wps_pubed_[i] = true;
      }
      break;
    }
  }

}

// void ExpSingleSub(const std_msgs::Bool& msg)
// {
//   geometry_msgs::PoseStamped trigger;
//   trigger.header.stamp = ros::Time::now();
//   trigger.header.frame_id = "map";
//   trigger.pose.position.x = 0.2;
//   trigger.pose.position.y = 0;
//   trigger.pose.position.x = 0;
//   trigger.pose.orientation.w = 0;
//   trigger.pose.orientation.x = 0;
//   trigger.pose.orientation.y = 0;
//   trigger.pose.orientation.z = 0;

//   exp_single_pointer->publish(trigger);
// }

int main(int argc, char** argv)
{
  ros::init(argc, argv, "point_list_pub");
  ros::NodeHandle nh;
  ros::NodeHandle nhPrivate = ros::NodeHandle("~");

  nhPrivate.getParam("namespace", antname);
  nhPrivate.getParam("distance_thrs", distance_thrs);

  // ROS
  // 订阅1车的位置
  ros::Subscriber subOdometry = nh.subscribe<nav_msgs::Odometry>("/ant01/state_estimation", 5, &OdometryHandler);
  // 发布1车的位置点
  ros::Publisher pubOdometry = nh.advertise<geometry_msgs::PointStamped>("/ant01/way_point", 5);
  pubOdometryPointer = &pubOdometry;
  //wps_sub
  ros::Subscriber subWps= nh.subscribe("/manual", 1, &WpsCbk);
  ros::Subscriber subWpsList=nh.subscribe("/goal_withgroup", 1, &WpsListCbk);
  //wps_pub
  // ros::Publisher wps_pub = nh.advertise<geometry_msgs::PoseStamped>("/ant01/way_point", 5);
  // wps_pub_pointer=&wps_pub;
  //exp_trigger
  // ros::Subscriber exp_single_sub=nh.subscribe("/exp_single", 1 ,&ExpSingleSub);
  // ros::Publisher exp_single_pub=nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal",1);
  // exp_single_pointer=&exp_single_pub;
  ros::spin();

  return 0;
}
