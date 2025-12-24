#pragma once
// ROS
#include "ros/ros.h"
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

// ROS topic type
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/apriltagBBox.h>
#include <quadrotor_msgs/apriltagBBoxes.h>
#include <quadrotor_msgs/GimbalState.h>
#include <quadrotor_msgs/BoundingBox.h>
#include "visualization_msgs/Marker.h"

// ROS tf
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

// pcl
#include <pcl/io/pcd_io.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

// C++
#include <thread>
#include <mutex>

// other 
#include "pointcloud_object_tracker/EKF.h"

namespace pointcloud_object_tracker {

class PointcloudObjectTracker
{
    public:
        PointcloudObjectTracker(ros::NodeHandle& nh);
        virtual ~PointcloudObjectTracker() {}
        void EKFProcess();

    private:
        void readParameters();
        void initialization();

        // register ros publishers and subscribers
        void register4debug();
        void registerPublisher();
        void registerSubscriber();
        void registerTimer();

        //callback function 
        void debugPCCallback(const sensor_msgs::PointCloud2ConstPtr &pc_msg);
        void debugOdomCallback(const nav_msgs::OdometryConstPtr &odom_msg);
        void debugGimbalAngleCallback(const quadrotor_msgs::GimbalStateConstPtr &gs_msg);
        void PCOdomCallback(const sensor_msgs::PointCloud2ConstPtr &pc_msg, const nav_msgs::OdometryConstPtr &odom_msg);
        void gimbalStateCallback(const quadrotor_msgs::GimbalStateConstPtr &gs_msg);
        void detectionBBoxesCallback(const quadrotor_msgs::apriltagBBoxesConstPtr &bboxes_msg);
        void detectionYoloBoxCallback(const quadrotor_msgs::BoundingBoxConstPtr &box_msg);
        void checkPCOdomCallback(const ros::TimerEvent& e);
        void mocapOdomCallback(const nav_msgs::OdometryConstPtr &odom_msg);
        void mocapLidarOdomCallback(const nav_msgs::OdometryConstPtr &odom_msg);
        // void liadrPCCallback(const sensor_msgs::PointCloud2ConstPtr &pc_msg);

        // 关键处理function
        void objectOdomRecoverFromVisual(Eigen::Vector3d odom_p, Eigen::Quaterniond odom_q,
                                         Eigen::Vector3d center_p_pixel, Eigen::Vector2i bbox_size);
        void objectTrackingFromPC();

        
        // utils function
        bool pointCloudCluster(pcl::PointCloud<pcl::PointXYZI> &cloud_in,
                               std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &cloud_out_vector,
                               std::vector<Eigen::Vector3d> &cluster_central_vector);
        double cross(const Eigen::Vector3d &p0, const Eigen::Vector3d &p1, const Eigen::Vector3d &p2);
        bool isInConvex(const Eigen::Vector3d &p0, const Eigen::Vector3d &p1, const Eigen::Vector3d &p2, const Eigen::Vector3d &p3, const Eigen::Vector3d &p);
        void calculateSearchBox();
        void calculateSearchBox1();
        void calculateSearchBox2(const Eigen::Vector3d &p_target);

        // ROS node handle
        ros::NodeHandle nh_;

        // ROS subscriber
        typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry> SyncPolicyPCOdom;
        typedef std::shared_ptr<message_filters::Synchronizer<SyncPolicyPCOdom>> SynchronizerPCOdom;

        std::shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> point_cloud_sub_;
        std::shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> robot_odom_sub_;
        SynchronizerPCOdom sync_pc_odom_;

        ros::Subscriber gimbal_state_sub_;
        ros::Subscriber detection_bboxes_sub_;
        ros::Subscriber mocap_object_odom_sub_;
        ros::Subscriber lidar_odom_sub_;
        ros::Subscriber mocap_lidar_odom_sub_;
        ros::Subscriber lidar_pc_sub_;

        ros::Subscriber debug_pc_sub_;
        ros::Subscriber debug_odom_sub_;
        ros::Subscriber debug_gimbal_sub_;

        // ROS publisher
        ros::Publisher cluster_object_pc_pub_;
        ros::Publisher without_object_pc_pub_;        
        ros::Publisher cluster_object_odom_pub_;
        ros::Publisher searchbox1_object_pc_pub_;
        ros::Publisher searchbox2_object_pc_pub_;
        ros::Publisher visual_object_odom_pub_;
        ros::Publisher ekf_object_odom_pub_;
        ros::Publisher search_bbox_pub_, search_bbox1_pub_;

        ros::Publisher object_waypoints_pub;

        // ROS Timer
        ros::Timer check_pcodom_timer_;

        //// parameters from config file
        // subscribe rostopic name
        std::string point_cloud_topic_;
        std::string robot_odom_topic_;
        std::string detection_bboxes_topic_;
        std::string gimbal_state_topic_;
        std::string mocap_odom_topic_;
        std::string mpcap_lidar_odom_topic_;
        
        // publish rostopic name 
        std::string cluster_object_point_cloud_topic_;
        std::string without_object_point_cloud_topic_;
        std::string searchbox1_object_point_cloud_topic_;
        std::string searchbox2_object_point_cloud_topic_;
        std::string cluster_object_odom_topic_;
        std::string visual_object_odom_pub_topic_;
        std::string ekf_object_odom_topic_;
        std::string search_box_topic_, search_box1_topic_;

        std::string waypoints_topic;

        // frame name
        std::string world_frame_;
        std::string lidar_frame_;

        // debug flag and tf flag 
        bool debug_flag_;
        bool tf_pub_flag_;

        // cluster parameters
        double cluster_tolerance_, cluster_min_size_, cluster_max_size_;

        // object parameters
        double object_length_, object_width_front_, object_width_behind_, object_height_high_, object_height_low_;
        double sbox1_length_, sbox1_front_, sbox1_behind_, sbox1_high_, sbox1_low_;
        double sbox2_length_, sbox2_front_, sbox2_behind_, sbox2_high_, sbox2_low_;
        double object_left_, object_right_;
        int random_factor_;
        double visual2pc_odom_diff_thr_;
        double person_height_, person_width_;

        // camera intrinsics
        double cam_fx_, cam_fy_, cam_cx_, cam_cy_;

        // EKF param
        int ekf_pred_times_thr_, ekf_frequence_;
        double ekf_sleep_time_;
        EKF x_ekf_, y_ekf_;
        bool ekf_process_;
        int ekf_pred_times_;

        // R, p between different frame
        Eigen::Matrix3d R_cam2pixel_;   
        Eigen::Matrix3d R_cam2ref_;              
        Eigen::Matrix3d R_ref2gimbal_;   
        Eigen::Matrix3d R_gimbal2lidar_; 
        Eigen::Vector3d P_gimbal2lidar_; 
        std::vector<double> p_gimbal2lidar_;
        std::vector<double> p_mocap2world_;
        Eigen::Vector3d P_mocap2world_;

        // some time-varying variables
        Eigen::Vector3d robot_odom_p_;
        Eigen::Quaterniond robot_odom_q_;
        ros::Time odom_pc_latest_t_;
        pcl::PointCloud<pcl::PointXYZI> point_cloud_in_;
        double camera_yaw_;
        quadrotor_msgs::apriltagBBox detection_bbox_;
        ros::Time pc_stamp_, detection_stamp_;
        Eigen::Vector3d robot2object_vec_;
        Eigen::Vector3d robot2object_vertical_vec_;
        Eigen::Vector3d sbox1_p0_, sbox1_p1_, sbox1_p2_, sbox1_p3_;
        double sbox_low_, sbox_high_;

        Eigen::Vector3d center_p_cam_;
        Eigen::Vector3d center_p_ref_;
        Eigen::Vector3d center_p_gimbal_;
        Eigen::Vector3d center_p_lidar_;
        Eigen::Vector3d center_p_world_;
        Eigen::Vector3d ekf_p_world_;

        Eigen::Vector3d mocap_lidar_p_;

        bool have_detection_;
        bool have_odom_;

        // some mutex
        std::mutex detection_mutex_, ekf_mutex_;

        // 
        int max_pc_size_ = 0;
        int min_pc_size_ = 1e9;
};

}
