#include "pointcloud_object_tracker/pointcloud_object_tracker.h"
namespace pointcloud_object_tracker {

PointcloudObjectTracker::PointcloudObjectTracker(ros::NodeHandle& nh) : nh_(nh) {
    // ROS_INFO("Initialize!!!!");
    readParameters();
    initialization();
}

void PointcloudObjectTracker::readParameters() {
    // ROS_INFO("readParameters!!!");
    // subscribe rostopic name
    nh_.getParam("pointcloud_object_tracker/point_cloud_topic", point_cloud_topic_);
    nh_.getParam("pointcloud_object_tracker/robot_odom_topic", robot_odom_topic_);
    nh_.getParam("pointcloud_object_tracker/detection_bboxes_topic", detection_bboxes_topic_);
    nh_.getParam("pointcloud_object_tracker/gimbal_state_topic", gimbal_state_topic_);
    
    // publish rostopic name 
    nh_.getParam("pointcloud_object_tracker/cluster_object_point_cloud_topic", cluster_object_point_cloud_topic_);
    nh_.getParam("pointcloud_object_tracker/without_object_point_cloud_topic", without_object_point_cloud_topic_);
    nh_.getParam("pointcloud_object_tracker/searchbox1_object_point_cloud_topic", searchbox1_object_point_cloud_topic_);
    nh_.getParam("pointcloud_object_tracker/searchbox2_object_point_cloud_topic", searchbox2_object_point_cloud_topic_);
    nh_.getParam("pointcloud_object_tracker/cluster_object_odom_topic", cluster_object_odom_topic_);
    nh_.getParam("pointcloud_object_tracker/visual_object_odom_pub_topic", visual_object_odom_pub_topic_);
    nh_.getParam("pointcloud_object_tracker/ekf_object_odom_topic", ekf_object_odom_topic_);
    nh_.getParam("pointcloud_object_tracker/search_box_topic", search_box_topic_);
    nh_.getParam("pointcloud_object_tracker/search_box1_topic", search_box1_topic_);
    nh_.getParam("pointcloud_object_tracker/mocap_odom_topic", mocap_odom_topic_);
    nh_.getParam("pointcloud_object_tracker/mocap_lidar_odom_topic", mpcap_lidar_odom_topic_);
    nh_.getParam("pointcloud_object_tracker/waypoints_topic",waypoints_topic);

    // frame name
    nh_.getParam("pointcloud_object_tracker/world_frame", world_frame_);
    nh_.getParam("pointcloud_object_tracker/lidar_frame", lidar_frame_);

    // debug flag and tf flag 
    nh_.getParam("pointcloud_object_tracker/debug_flag", debug_flag_);
    nh_.getParam("pointcloud_object_tracker/tf_pub_flag", tf_pub_flag_);

    // cluster parameters
    nh_.getParam("pointcloud_object_tracker/cluster_tolerance", cluster_tolerance_);
    nh_.getParam("pointcloud_object_tracker/cluster_min_size", cluster_min_size_);
    nh_.getParam("pointcloud_object_tracker/cluster_max_size", cluster_max_size_);

    // object parameters
    nh_.getParam("pointcloud_object_tracker/sbox1_length", sbox1_length_);
    nh_.getParam("pointcloud_object_tracker/sbox1_front", sbox1_front_);
    nh_.getParam("pointcloud_object_tracker/sbox1_behind", sbox1_behind_);
    nh_.getParam("pointcloud_object_tracker/sbox1_high", sbox1_high_);
    nh_.getParam("pointcloud_object_tracker/sbox1_low", sbox1_low_);

    nh_.getParam("pointcloud_object_tracker/sbox2_length", sbox2_length_);
    nh_.getParam("pointcloud_object_tracker/sbox2_front", sbox2_front_);
    nh_.getParam("pointcloud_object_tracker/sbox2_behind", sbox2_behind_);
    nh_.getParam("pointcloud_object_tracker/sbox2_high", sbox2_high_);
    nh_.getParam("pointcloud_object_tracker/sbox2_low", sbox2_low_);

    nh_.getParam("pointcloud_object_tracker/visual2pc_odom_diff_thr", visual2pc_odom_diff_thr_);
    nh_.getParam("pointcloud_object_tracker/person_height", person_height_);
    nh_.getParam("pointcloud_object_tracker/person_width", person_width_);

    // camera intrinsics
    nh_.getParam("camera/cam_fx", cam_fx_);
    nh_.getParam("camera/cam_fy", cam_fy_);
    nh_.getParam("camera/cam_cx", cam_cx_);
    nh_.getParam("camera/cam_cy", cam_cy_);

    // EKF param
    nh_.getParam("ekf/ekf_frequence", ekf_frequence_);
    nh_.getParam("ekf/ekf_pred_times_thr", ekf_pred_times_thr_);
    ekf_sleep_time_ = 1.0 / ekf_frequence_ * 1000;

    // R, p between different frame 
    nh_.getParam("pointcloud_object_tracker/p_gimbal2lidar", p_gimbal2lidar_);
    nh_.getParam("pointcloud_object_tracker/p_mocap2world", p_mocap2world_);
}

void PointcloudObjectTracker::initialization() {
    // ROS_INFO("initialization!!!");

    // EKF initialization
    x_ekf_.initialization(nh_);
    y_ekf_.initialization(nh_);
    ekf_process_ = false;
    ekf_pred_times_ = 0;

    // R, p between different frame
    R_cam2pixel_ << cam_fx_, 0, cam_cx_, 
                    0, cam_fy_, cam_cy_, 
                    0, 0, 1;

    R_cam2ref_  <<  0, 0, 1,
                    -1, 0, 0,
                    0,-1, 0;

    R_gimbal2lidar_ <<  1, 0, 0,
                        0, 1, 0,
                        0, 0, 1;

    P_gimbal2lidar_ << p_gimbal2lidar_[0], p_gimbal2lidar_[1], p_gimbal2lidar_[2];
    P_mocap2world_ << p_mocap2world_[0], p_mocap2world_[1], p_mocap2world_[2];

    robot_odom_p_(0) = 0;
    robot_odom_p_(1) = 0;
    robot_odom_p_(2) = 1.2;
    robot_odom_q_.w() = 1.0;
    robot_odom_q_.x() = 0;
    robot_odom_q_.y() = 0;
    robot_odom_q_.z() = 0;

    have_detection_ = false;
    have_odom_ = false;

    if (debug_flag_) {
        register4debug();
    } else {
        registerSubscriber();
        registerPublisher();
    }
}

/******************************Publisher and Subscriber Function******************************/
/*
功能：注册所有的publiser
*/
void PointcloudObjectTracker::registerPublisher() {
    cluster_object_pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(cluster_object_point_cloud_topic_, 1); //聚类之后车的点云 
    without_object_pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(without_object_point_cloud_topic_, 1);// 剔除了物体的点云之后的雷达点云
    searchbox1_object_pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(searchbox1_object_point_cloud_topic_, 1);// 搜索框内物体的的雷达点云
    searchbox2_object_pc_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(searchbox2_object_point_cloud_topic_, 1);// 抠除框内物体的的雷达点云
    cluster_object_odom_pub_ = nh_.advertise<nav_msgs::Odometry>(cluster_object_odom_topic_, 1);// 根据聚类结果计算得到的车的odom
    visual_object_odom_pub_ = nh_.advertise<nav_msgs::Odometry>(visual_object_odom_pub_topic_, 1); // 直接根据图像恢复的odom
    ekf_object_odom_pub_ = nh_.advertise<nav_msgs::Odometry>(ekf_object_odom_topic_, 1); //ekf恢复的odom
    search_bbox_pub_ = nh_.advertise<visualization_msgs::Marker>(search_box_topic_, 1);  // 矩阵搜索框，与坐标轴平行
    search_bbox1_pub_ = nh_.advertise<visualization_msgs::Marker>(search_box1_topic_, 1); // 改进搜索框，与obj与rob的连线方向平行

    object_waypoints_pub=nh_.advertise<geometry_msgs::PointStamped>(waypoints_topic,5);
}
/*
功能：注册所有的subscriber
*/
void PointcloudObjectTracker::registerSubscriber() {
    // point_cloud and odom sync
    point_cloud_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh_, point_cloud_topic_, 10, ros::TransportHints().tcpNoDelay()));
    robot_odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(nh_, robot_odom_topic_, 100, ros::TransportHints().tcpNoDelay()));
    sync_pc_odom_.reset(new message_filters::Synchronizer<SyncPolicyPCOdom>(
        SyncPolicyPCOdom(200), *point_cloud_sub_, *robot_odom_sub_));
    sync_pc_odom_->registerCallback(boost::bind(&PointcloudObjectTracker::PCOdomCallback, this, _1, _2));

    /*订阅动捕数据*/
    // mocap_lidar_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>( mpcap_lidar_odom_topic_, 100, &PointcloudObjectTracker::mocapLidarOdomCallback, this);
    // mocap_object_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>( mocap_odom_topic_, 100, &PointcloudObjectTracker::mocapOdomCallback, this);
    
    /*订阅云台角度和yolo检测框*/
    gimbal_state_sub_ = nh_.subscribe<quadrotor_msgs::GimbalState>(gimbal_state_topic_, 10, &PointcloudObjectTracker::gimbalStateCallback, this);
    // detection bbox subscriber
    detection_bboxes_sub_ = nh_.subscribe<quadrotor_msgs::BoundingBox>(detection_bboxes_topic_, 10, &PointcloudObjectTracker::detectionYoloBoxCallback, this);
}



/******************************Subscribe Callback Function******************************/
/*
功能：订阅云台状态的回调函数
*/
void PointcloudObjectTracker::gimbalStateCallback(const quadrotor_msgs::GimbalStateConstPtr &gs_msg) {
    // ROS_WARN("gimbalStateCallback!!!");
    camera_yaw_ = gs_msg->angle; 
    Eigen::Vector3d ea_yaw(camera_yaw_,0,0); 
    // 用云台的yaw角计算camref系到gimbal系的旋转矩阵
    R_ref2gimbal_ =  Eigen::AngleAxisd(ea_yaw[0], ::Eigen::Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(ea_yaw[1], ::Eigen::Vector3d::UnitY()) *
                     Eigen::AngleAxisd(ea_yaw[2], ::Eigen::Vector3d::UnitX());
}

/*
功能：订阅yolo视觉识别结果的回调函数
*/
void PointcloudObjectTracker::detectionYoloBoxCallback(const quadrotor_msgs::BoundingBoxConstPtr &box_msg) {
    // ROS_WARN("detectionYoloBoxCallback");
    if ((!have_odom_) || (box_msg->id <0)) {
        return;
    }
    have_detection_ = true;

    Eigen::Vector3d detection_center_point((box_msg->xmin+box_msg->xmax)/2, (box_msg->ymin+box_msg->ymax)/2, 1);
    Eigen::Vector2i bbox_size(fabs(box_msg->xmin-box_msg->xmax), fabs(box_msg->ymin-box_msg->ymax));
    std::cout<<"x="<<detection_center_point[0]<<" y="<<detection_center_point[1];
    // ros::Time t1 = ros::Time::now();
    objectOdomRecoverFromVisual(robot_odom_p_, robot_odom_q_, detection_center_point, bbox_size);
    // ros::Time t2 = ros::Time::now();
    // std::cout << "====================" << std::endl;
    // std::cout << (t2-t1).toSec() * 1000 << std::endl;
    // std::cout << "====================" << std::endl;
    
}
/*
功能：订阅apriltag视觉识别结果的回调函数
*/
void PointcloudObjectTracker::detectionBBoxesCallback(const quadrotor_msgs::apriltagBBoxesConstPtr &bboxes_msg) {
     ROS_WARN("detectionBboxesCallback");
    if ((!have_odom_) || (bboxes_msg->apriltag_boxes.size() == 0)) {
        return;
    } 
    have_detection_ = true;

    // 只选择置信度最大的检测结果，计算检测框的中心、两个边长，apriltag结果和yolo的数据格式不同 
    detection_bbox_ = (*bboxes_msg).apriltag_boxes[0];
    detection_stamp_ = bboxes_msg->header.stamp;

    Eigen::Vector3d detection_center_point(detection_bbox_.center[0], detection_bbox_.center[1], 1);
    int x_size_pixel = fabs(detection_bbox_.left_top[0] - detection_bbox_.right_bottom[0]);
    int y_size_pixel = fabs(detection_bbox_.left_top[1] - detection_bbox_.right_bottom[1]);
    Eigen::Vector2i bbox_size(x_size_pixel, y_size_pixel);

    // ros::Time t1 = ros::Time::now();
    objectOdomRecoverFromVisual(robot_odom_p_, robot_odom_q_, detection_center_point, bbox_size);
    // ros::Time t2 = ros::Time::now();
    // std::cout << "====================" << std::endl;
    // std::cout << (t2-t1).toSec() * 1000 << std::endl;
    // std::cout << "====================" << std::endl;
}

/*
功能：订阅点云和odom的同步回调函数
*/
void PointcloudObjectTracker::PCOdomCallback(const sensor_msgs::PointCloud2ConstPtr &pc_msg, const nav_msgs::OdometryConstPtr &odom_msg)
{   
    //  ROS_WARN("PCOdomCallback");
    // std::cout<<"PCODOMCallbcak"<<std::endl;
    have_odom_ = true;
    odom_pc_latest_t_ = ros::Time::now();
    robot_odom_p_(0) = odom_msg->pose.pose.position.x;
    robot_odom_p_(1) = odom_msg->pose.pose.position.y;
    robot_odom_p_(2) = odom_msg->pose.pose.position.z;
    robot_odom_q_.w() = odom_msg->pose.pose.orientation.w;
    robot_odom_q_.x() = odom_msg->pose.pose.orientation.x;
    robot_odom_q_.y() = odom_msg->pose.pose.orientation.y;
    robot_odom_q_.z() = odom_msg->pose.pose.orientation.z;

    pc_stamp_ = pc_msg->header.stamp;
    pcl::fromROSMsg(*pc_msg, point_cloud_in_);

    // ros::Time t1 = ros::Time::now();
    objectTrackingFromPC();
    // ros::Time t2 = ros::Time::now();
    // std::cout << "====================" << std::endl;
    // std::cout << (t2-t1).toSec() * 1000 << std::endl;
    // std::cout << "====================" << std::endl;
    
    // 发布liadr系和world系的tf，用于rviz显示
    if (tf_pub_flag_) {
        static tf::TransformBroadcaster br;
        tf::Transform                   transform;
        tf::Quaternion                  q;
        transform.setOrigin(tf::Vector3(odom_msg->pose.pose.position.x, \
                                        odom_msg->pose.pose.position.y, \
                                        odom_msg->pose.pose.position.z));
        q.setW(odom_msg->pose.pose.orientation.w);
        q.setX(odom_msg->pose.pose.orientation.x);
        q.setY(odom_msg->pose.pose.orientation.y);
        q.setZ(odom_msg->pose.pose.orientation.z);
        transform.setRotation( q );
        br.sendTransform( tf::StampedTransform( transform, odom_msg->header.stamp, world_frame_, lidar_frame_)); 
    }
}
/*
功能：从点云中扣除运动物体并进行聚类、ekf跟踪
*/
void PointcloudObjectTracker::objectTrackingFromPC() {
    // ROS_WARN("objectTrackingFromPC");
    //有收到检测结果或ekf进程才进行聚类
    if( have_detection_  || ekf_process_) {
        have_detection_ = false;
        // have_odom_ = false;
    }
    else {
        sensor_msgs::PointCloud2 output_out;
        pcl::toROSMsg(point_cloud_in_, output_out);
        output_out.header.frame_id = world_frame_;
        output_out.header.stamp = pc_stamp_;
        without_object_pc_pub_.publish(output_out);
        std::cout<<"no detection"<<std::endl;
        return;
    }

    // step 1: 根据视觉识别bbox的中心点和对物体形状的先验信息，在gimbal系下确定搜索范围   
    calculateSearchBox1();

    // step 2: 筛选出search_box1中的点云
    Eigen::Vector3d temp_point_world;
    pcl::PointCloud<pcl::PointXYZI> point_cloud_in_bbox;
    std::cout <<point_cloud_in_.points.size()<<std::endl;
    for(size_t i = 0; i < point_cloud_in_.points.size(); i++) {
        temp_point_world[0] =  point_cloud_in_.points[i].x;
        temp_point_world[1] =  point_cloud_in_.points[i].y;
        temp_point_world[2] =  point_cloud_in_.points[i].z;

        // 判断temp_point_world_的投影是不是落在四边形sbox1内
        if (isInConvex(sbox1_p0_, sbox1_p1_, sbox1_p2_, sbox1_p3_, temp_point_world) && (temp_point_world[2] > sbox_low_ ) && (temp_point_world[2] < sbox_high_)) {
                point_cloud_in_bbox.push_back(point_cloud_in_.points[i]);
        }
    }
    
    sensor_msgs::PointCloud2 output_in;
    pcl::toROSMsg(point_cloud_in_bbox, output_in);
    output_in.header.frame_id = world_frame_;
    output_in.header.stamp = pc_stamp_;
    searchbox1_object_pc_pub_.publish(output_in);

    // step 3: 对搜索框中的物体点云进行聚类，筛选，计算聚类中心
    // std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> object_point_cloud_cluster;
    // std::vector<Eigen::Vector3d> cluster_central_vector;
    // if( point_cloud_in_bbox.points.size() > 0 ) {
    //     if( !pointCloudCluster(point_cloud_in_bbox, object_point_cloud_cluster, cluster_central_vector) ) {
    //         ROS_WARN("No clusters!!!There are too few points on the object!!!");
    //         std::cout << "  " << point_cloud_in_bbox.size() << std::endl;
    //         return;
    //     }
    // }
    // else {
    //     ROS_WARN("NO object in the point cloud!!!");
    //     return;
    // }
    
    // TODO 这里如果最大数量的效果不好，可以用距离变化来筛选
    //pcl::PointCloud<pcl::PointXYZI>::Ptr car_point_cloud;
    //car_point_cloud = object_point_cloud_cluster[0];
    // for( size_t i = 0; i < object_point_cloud_cluster.size(); i++ ) {
    //     if( car_point_cloud->points.size() < object_point_cloud_cluster[i]->points.size() )
    //         car_point_cloud = object_point_cloud_cluster[i];
    // }

    Eigen::Vector3d current_car_p{0,0,0};
    Eigen::Vector3d temp_car_point;
    //double pc_size = car_point_cloud->points.size();
    double pc_size = point_cloud_in_bbox.size();
    if (pc_size == 0) {
        return;
    }
    std::cout <<"pc_size is:"<<pc_size<<std::endl;
    for( size_t i = 0; i < pc_size; i++ )
    {
        temp_car_point[0] =  point_cloud_in_bbox.points[i].x;
        temp_car_point[1] =  point_cloud_in_bbox.points[i].y;
        temp_car_point[2] =  point_cloud_in_bbox.points[i].z;
        // car_point_cloud->points[i].x = temp_car_point[0];
        // car_point_cloud->points[i].y = temp_car_point[1];
        // car_point_cloud->points[i].z = temp_car_point[2];
        current_car_p = current_car_p + temp_car_point;
    }
    current_car_p = current_car_p / pc_size;
    // 发布聚类点云和聚类中心
    sensor_msgs::PointCloud2 output;
    //pcl::toROSMsg(*car_point_cloud, output);
    pcl::toROSMsg(point_cloud_in_bbox, output);
    output.header.frame_id = world_frame_;
    output.header.stamp = pc_stamp_;
    cluster_object_pc_pub_.publish(output);

    nav_msgs::Odometry odom_msg;
    odom_msg.header.frame_id = world_frame_;
    odom_msg.header.stamp = pc_stamp_;
    odom_msg.pose.pose.position.x = current_car_p[0];
    odom_msg.pose.pose.position.y = current_car_p[1];
    odom_msg.pose.pose.position.z = current_car_p[2];
    odom_msg.pose.pose.orientation.w = 1.0;
    cluster_object_odom_pub_.publish(odom_msg);

    // 这里用yolo近大远小得到的参考对点云扣的odom进行一个滤波
    if( ( current_car_p -  center_p_world_).norm() > visual2pc_odom_diff_thr_ ) {
        ROS_ERROR("The object odom from PC is too far away from the yolo!!!");
        return;
    }

    // //Waypoint Pub
    // geometry_msgs::PointStamped center_point_msg;

    // // 设置PointStamped消息的时间戳和参考坐标系
    // center_point_msg.header.stamp = pc_stamp_;
    // center_point_msg.header.frame_id = world_frame_;
    // // center_point_msg.header.frame_id = "ant01/vehicle";

    // // 设置PointStamped消息的坐标值
    // center_point_msg.point.x = current_car_p[0];
    // center_point_msg.point.y = current_car_p[1];
    // center_point_msg.point.z = current_car_p[2];

    // // 发布中心点坐标
    // object_waypoints_pub.publish(center_point_msg);

    // step 4: 根据聚类中心计算扣除框，这个框的大小会比搜索框更大，为了建图服务
    calculateSearchBox2(current_car_p);

    pcl::PointCloud<pcl::PointXYZI> point_cloud_in_bbox2;
    pcl::PointCloud<pcl::PointXYZI> point_cloud_out_bbox2;
    for(size_t i = 0; i < point_cloud_in_.points.size(); i++)
    {
        temp_point_world[0] =  point_cloud_in_.points[i].x;
        temp_point_world[1] =  point_cloud_in_.points[i].y;
        temp_point_world[2] =  point_cloud_in_.points[i].z;

        // 判断temp_point_world_的投影是不是落在四边形sbox1内
        if (isInConvex(sbox1_p0_, sbox1_p1_, sbox1_p2_, sbox1_p3_, temp_point_world) && (temp_point_world[2] > sbox_low_ ) && (temp_point_world[2] < sbox_high_)) {
                point_cloud_in_bbox2.push_back(point_cloud_in_.points[i]);
        } else {
            point_cloud_out_bbox2.push_back(point_cloud_in_.points[i]);
        }
    }

    // step 5: 发布搜索框中的物体点云和扣除运动物体的点云
    sensor_msgs::PointCloud2 output_out;
    pcl::toROSMsg(point_cloud_out_bbox2, output_out);
    output_out.header.frame_id = world_frame_;
    output_out.header.stamp = pc_stamp_;
    without_object_pc_pub_.publish(output_out);

    // sensor_msgs::PointCloud2 output_in;
    pcl::toROSMsg(point_cloud_in_bbox2, output_in);
    output_in.header.frame_id = world_frame_;
    output_in.header.stamp = pc_stamp_;
    searchbox2_object_pc_pub_.publish(output_in);

    // step 6: 进行ekf跟踪
    if( ekf_process_ )
    {
        // update
        ekf_mutex_.lock();
        x_ekf_.update( current_car_p[0] );
        y_ekf_.update( current_car_p[1] );
        ekf_pred_times_ = 0;
        ekf_mutex_.unlock();
    } else {
        double delta_t = 1.0 / ekf_frequence_;
        x_ekf_.resetEKF( delta_t, current_car_p[0] );
        y_ekf_.resetEKF( delta_t, current_car_p[1] );
        ekf_process_ = true;
    }
}

/*
功能：直接从视觉检测的结果恢复被识别物体在世界系下的odom
*/
void PointcloudObjectTracker::objectOdomRecoverFromVisual(  Eigen::Vector3d odom_p, Eigen::Quaterniond odom_q,
                                                            Eigen::Vector3d center_p_pixel, Eigen::Vector2i bbox_size) {
    // step 1: 计算cam系下识别bbox的中心点坐标
    //center_p_cam_tmp=(x/z,y/z,1)
    Eigen::Vector3d center_p_cam_tmp = R_cam2pixel_.inverse() * center_p_pixel;

    // 利用近大远小恢复尺度
    //？用宽度推算深度应该用cam_fx_?
    //这里相机的xy方向缩放系数一样的af(fx)=bf(fy)=605.4744873046875
    double Z;
    // Z = person_width_ * cam_fy_ / bbox_size[0];
    Z = person_width_ * cam_fx_ / bbox_size[0];
    center_p_cam_ = Z * center_p_cam_tmp;

    // step 2: 计算camref、gimbal、liadr、world系下中心点的坐标
    Eigen::Vector3d ea_yaw(camera_yaw_, 0, 0);
    Eigen::Matrix3d R_ref2gimbal;
    R_ref2gimbal =  Eigen::AngleAxisd(ea_yaw[0], ::Eigen::Vector3d::UnitZ()) *
                    Eigen::AngleAxisd(ea_yaw[1], ::Eigen::Vector3d::UnitY()) *
                    Eigen::AngleAxisd(ea_yaw[2], ::Eigen::Vector3d::UnitX());
    center_p_ref_ = R_cam2ref_ * center_p_cam_;
    center_p_gimbal_ = R_ref2gimbal * center_p_ref_;
    center_p_lidar_ = R_gimbal2lidar_ * center_p_gimbal_ + P_gimbal2lidar_;
    center_p_world_ = odom_q * center_p_lidar_ + odom_p;
    // center_p_world_ = odom_q * center_p_lidar_;
    robot2object_vec_ << center_p_world_[0] - odom_p[0], center_p_world_[1] - odom_p[1], 0;
    robot2object_vec_.normalize();
    robot2object_vertical_vec_ << robot2object_vec_[1], -robot2object_vec_[0], 0;
    
    // step 3: 将world系下center_p的odom发布出去
    nav_msgs::Odometry odom_msg;
    odom_msg.header.frame_id = world_frame_;
    odom_msg.header.stamp = pc_stamp_;
    odom_msg.pose.pose.position.x = center_p_world_[0];
    odom_msg.pose.pose.position.y = center_p_world_[1];
    odom_msg.pose.pose.position.z = center_p_world_[2];
    odom_msg.pose.pose.orientation.w = 1.0;
    visual_object_odom_pub_.publish(odom_msg);
}

/*
功能：EKF
*/
void PointcloudObjectTracker::EKFProcess()
{
    int ekf_sleep_time_ms = (int)ekf_sleep_time_;
    // std::cout << ekf_sleep_time_ms << std::endl;
    bool ekf_process_flag;
    while(ros::ok())
    {
        std::this_thread::sleep_for( std::chrono::milliseconds( ekf_sleep_time_ms ) );
        nav_msgs::Odometry odom_msg;
        Eigen::Vector2d x_state, y_state;

        if( !ekf_process_ ) {
            odom_msg.child_frame_id = "case1";
            // std::cout << "ekf no start" << std::endl;
        } else {
            ekf_mutex_.lock();
            x_ekf_.prediction();
            y_ekf_.prediction();

            x_state = x_ekf_.getState();
            y_state = y_ekf_.getState();

            ekf_pred_times_++;
            if( ekf_pred_times_ > ekf_pred_times_thr_ )
            {
                ekf_pred_times_ = 0;
                ekf_process_ = false;
            }
            ekf_process_flag = ekf_process_;
            ekf_mutex_.unlock();

            if( !ekf_process_flag )
            {
                std::cout << "detection fail too long time" << std::endl;
                odom_msg.child_frame_id = "case2";
            } 
        }
        //  pub ekf result
        ekf_p_world_[0] =  x_state[0];
        ekf_p_world_[1] =  y_state[0];
        ekf_p_world_[2] = center_p_world_[2];
        odom_msg.header.stamp = pc_stamp_;
        odom_msg.header.frame_id = world_frame_;
        odom_msg.pose.pose.position.x = x_state[0];
        odom_msg.pose.pose.position.y = y_state[0];
        odom_msg.pose.pose.position.z = 1.2;
        odom_msg.pose.pose.orientation.w = 1.0;
        odom_msg.twist.twist.linear.x = x_state[1];
        odom_msg.twist.twist.linear.y = y_state[1];
        odom_msg.twist.twist.linear.z = 0.0;
        ekf_object_odom_pub_.publish(odom_msg);


    //Waypoint Pub
    geometry_msgs::PointStamped center_point_msg;

    // 设置PointStamped消息的时间戳和参考坐标系
    center_point_msg.header.stamp = pc_stamp_;
    center_point_msg.header.frame_id = world_frame_;
    // center_point_msg.header.frame_id = "ant01/vehicle";

    // 设置PointStamped消息的坐标值
    center_point_msg.point.x = ekf_p_world_[0];
    center_point_msg.point.y = ekf_p_world_[1];
    center_point_msg.point.z = ekf_p_world_[2];

    // 发布中心点坐标
    object_waypoints_pub.publish(center_point_msg);
    }
}

/******************************Debug Function******************************/
void PointcloudObjectTracker::register4debug() {
    debug_pc_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(point_cloud_topic_, 1, &PointcloudObjectTracker::debugPCCallback, this);
    debug_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(robot_odom_topic_, 1, &PointcloudObjectTracker::debugOdomCallback, this);
    debug_gimbal_sub_ = nh_.subscribe<quadrotor_msgs::GimbalState>(gimbal_state_topic_, 1, &PointcloudObjectTracker::debugGimbalAngleCallback, this);
}

void PointcloudObjectTracker::debugPCCallback(const sensor_msgs::PointCloud2ConstPtr& pc_msg) {
    // ROS_INFO("debug_pc_callback");
    pc_stamp_ = pc_msg->header.stamp;
    pcl::fromROSMsg(*pc_msg, point_cloud_in_);

    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(point_cloud_in_, output);
    output.header.frame_id = world_frame_;
    output.header.stamp = pc_stamp_;
    cluster_object_pc_pub_.publish(output);
}

void PointcloudObjectTracker::debugOdomCallback(const nav_msgs::OdometryConstPtr &odom_msg) {
    // ROS_INFO("debug_odom_callback");
    have_odom_ = true;
    odom_pc_latest_t_ = ros::Time::now();
    robot_odom_p_(0) = odom_msg->pose.pose.position.x;
    robot_odom_p_(1) = odom_msg->pose.pose.position.y;
    robot_odom_p_(2) = odom_msg->pose.pose.position.z;
    robot_odom_q_.w() = odom_msg->pose.pose.orientation.w;
    robot_odom_q_.x() = odom_msg->pose.pose.orientation.x;
    robot_odom_q_.y() = odom_msg->pose.pose.orientation.y;
    robot_odom_q_.z() = odom_msg->pose.pose.orientation.z;
}

void PointcloudObjectTracker::debugGimbalAngleCallback(const quadrotor_msgs::GimbalStateConstPtr &gs_msg) {
    // ROS_INFO("debug_gimbal_state_callback");
}

/******************************Utils Function******************************/
/*
功能：对输入的点云进行聚类
输入：原始点云
输出：聚类完成的点云集向量，点云中心向量
*/
bool PointcloudObjectTracker::pointCloudCluster(pcl::PointCloud<pcl::PointXYZI> &cloud_in,
                                        std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &cloud_out_vector,
                                        std::vector<Eigen::Vector3d> &cluster_central_vector)
{
    pcl::PointCloud<pcl::PointXYZI> temp_cloud = cloud_in;
    pcl::PointCloud<pcl::PointXYZI>::Ptr temp_cloud_ptr = temp_cloud.makeShared();
    pcl::search::KdTree<pcl::PointXYZI>::Ptr temp_cloud_kdtree(new pcl::search::KdTree<pcl::PointXYZI>);
    temp_cloud_kdtree->setInputCloud(temp_cloud_ptr);

    pcl::EuclideanClusterExtraction<pcl::PointXYZI> cluster_extraction;
    cluster_extraction.setClusterTolerance(cluster_tolerance_);
    cluster_extraction.setMinClusterSize(cluster_min_size_);
    cluster_extraction.setMaxClusterSize(cluster_max_size_);
    cluster_extraction.setSearchMethod(temp_cloud_kdtree);
    cluster_extraction.setInputCloud(temp_cloud_ptr);
    std::vector<pcl::PointIndices> clusters;
    cluster_extraction.extract(clusters);

    bool cluster_success = false;
    int cluster_num = 0;
    int point_cloud_size = 0;
    for (auto i = clusters.begin(); i != clusters.end(); ++i)
    {
        cluster_num++;
        pcl::PointCloud<pcl::PointXYZI>::Ptr current_cluster(new pcl::PointCloud<pcl::PointXYZI>);
        // if the position change too large, this cluster is wrong
        Eigen::Vector3d temp_car_point;
        Eigen::Vector3d temp_current_car_p{0,0,0};
        pcl::PointXYZI temp_point;
        for (std::vector<int>::const_iterator point = i->indices.begin(); point != i->indices.end(); point++)
        {
            temp_car_point[0] = temp_cloud_ptr->points[*point].x;
            temp_car_point[1] = temp_cloud_ptr->points[*point].y;
            temp_car_point[2] = temp_cloud_ptr->points[*point].z;
            current_cluster->points.push_back(temp_cloud_ptr->points[*point]);
            temp_current_car_p = temp_current_car_p + temp_car_point;
        }
        temp_current_car_p = temp_current_car_p/current_cluster->points.size();

        cluster_success = true;
        cloud_out_vector.push_back(current_cluster);
        cluster_central_vector.push_back(temp_current_car_p);
    }

    return cluster_success;
}
/*
功能：计算向量(p1-p0)，和(p2-p0)的叉积
*/
double PointcloudObjectTracker::cross(const Eigen::Vector3d &p0, const Eigen::Vector3d &p1, const Eigen::Vector3d &p2) {
    return (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1]);
}
/*
功能：判断点p，是否在由(p0,p1,p2,p3)按顺时针组织的凸四边形的内部
*/
bool PointcloudObjectTracker::isInConvex(const Eigen::Vector3d &p0, const Eigen::Vector3d &p1, const Eigen::Vector3d &p2, const Eigen::Vector3d &p3, const Eigen::Vector3d &p) {
    return (cross(p0, p, p1) > 0) && (cross(p1, p, p2) > 0) && (cross(p2, p, p3) > 0) && (cross(p3, p, p0) > 0); 
}

/*
功能：以通过视觉检测结果恢复的center_p_world为中心计算可能是物体点云的搜索框，简单处理，与x,y轴平行的矩形
注意：以Marker显示3D box的时候对定点的顺序有规定
      7 -------- 4
    / |         /|
    6 -------- 5 .
    | |        | |
    . 3 -------- 0
    |/         |/
    2 -------- 1
*/
// void PointcloudObjectTracker::calculateSearchBox() {
//     double x_min = center_p_world_[0] - object_width_front_;
//     double x_max = center_p_world_[0] + object_width_behind_;
//     double y_min = center_p_world_[1] - object_length_/2;
//     double y_max = center_p_world_[1] + object_length_/2;
//     double z_min = center_p_world_[2] - object_height_low_;
//     double z_max = center_p_world_[2] + object_height_high_;

//     visualization_msgs::Marker marker;
//     marker.header.frame_id = world_frame_;
//     marker.header.stamp = pc_stamp_;
//     marker.type = visualization_msgs::Marker::LINE_LIST;
//     marker.action = visualization_msgs::Marker::ADD;
//     marker.pose.orientation.w = 1.0;
//     marker.scale.x = 0.03;

//     geometry_msgs::Point p0, p1, p2, p3, p4, p5, p6, p7;
//     p0.x = x_max;   p0.y = y_min;   p0.z = z_min;
//     p1.x = x_min;   p1.y = y_min;   p1.z = z_min;
//     p2.x = x_min;   p2.y = y_max;   p2.z = z_min;
//     p3.x = x_max;   p3.y = y_max;   p3.z = z_min;

//     p4.x = x_max;   p4.y = y_min;   p4.z = z_max;
//     p5.x = x_min;   p5.y = y_min;   p5.z = z_max;
//     p6.x = x_min;   p6.y = y_max;   p6.z = z_max;
//     p7.x = x_max;   p7.y = y_max;   p7.z = z_max;
    
//     marker.points.push_back(p0);    marker.points.push_back(p1);
//     marker.points.push_back(p1);    marker.points.push_back(p2);
//     marker.points.push_back(p2);    marker.points.push_back(p3);
//     marker.points.push_back(p3);    marker.points.push_back(p0);

//     marker.points.push_back(p4);    marker.points.push_back(p5);
//     marker.points.push_back(p5);    marker.points.push_back(p6);
//     marker.points.push_back(p6);    marker.points.push_back(p7);
//     marker.points.push_back(p7);    marker.points.push_back(p4);

//     marker.points.push_back(p0);    marker.points.push_back(p4);
//     marker.points.push_back(p1);    marker.points.push_back(p5);
//     marker.points.push_back(p2);    marker.points.push_back(p6);
//     marker.points.push_back(p3);    marker.points.push_back(p7);

//     marker.color.b = 1.0;
//     marker.color.a = 0.5;
//     search_bbox_pub_.publish(marker);
// }
/*
功能：以通过视觉检测结果恢复的center_p_world为中心计算可能是物体点云的搜索框，较复杂：以robot和center_p的连线方向（视野朝向）和垂直方向为两个边向量构造四边形
*/
//cube中心高度与odom高度相同，在同一高度绘制构造四边形，朝向为robot和center_p的连线方向（视野朝向），再由四边形边界点（相当于cube中间切面的四边形）向上和向下生成p0-p7
void PointcloudObjectTracker::calculateSearchBox1() {
    visualization_msgs::Marker marker, marker1;

    marker1.header.frame_id = world_frame_;
    marker1.header.stamp = pc_stamp_;
    marker1.type = visualization_msgs::Marker::LINE_LIST;
    marker1.action = visualization_msgs::Marker::ADD;
    marker1.pose.orientation.w = 1.0;
    marker1.scale.x = 0.03;

    sbox1_p0_ = center_p_world_ + sbox1_behind_ * robot2object_vec_ + 0.5 * sbox1_length_ * robot2object_vertical_vec_;
    sbox1_p1_ = center_p_world_ - sbox1_front_  * robot2object_vec_ + 0.5 * sbox1_length_ * robot2object_vertical_vec_;
    sbox1_p2_ = center_p_world_ - sbox1_front_  * robot2object_vec_ - 0.5 * sbox1_length_ * robot2object_vertical_vec_;
    sbox1_p3_ = center_p_world_ + sbox1_behind_ * robot2object_vec_ - 0.5 * sbox1_length_ * robot2object_vertical_vec_;
    sbox_low_ = sbox1_p0_[2] - sbox1_low_;
    sbox_high_ = sbox1_p0_[2] + sbox1_high_;

    geometry_msgs::Point p0, p1, p2, p3, p4, p5, p6, p7;
    p0.x = sbox1_p0_[0]; p0.y = sbox1_p0_[1]; p0.z = sbox1_p0_[2] - sbox1_low_;
    p1.x = sbox1_p1_[0]; p1.y = sbox1_p1_[1]; p1.z = sbox1_p1_[2] - sbox1_low_;
    p2.x = sbox1_p2_[0]; p2.y = sbox1_p2_[1]; p2.z = sbox1_p2_[2] - sbox1_low_;
    p3.x = sbox1_p3_[0]; p3.y = sbox1_p3_[1]; p3.z = sbox1_p3_[2] - sbox1_low_;
    p4.x = sbox1_p0_[0]; p4.y = sbox1_p0_[1]; p4.z = sbox1_p0_[2] + sbox1_high_;
    p5.x = sbox1_p1_[0]; p5.y = sbox1_p1_[1]; p5.z = sbox1_p1_[2] + sbox1_high_;
    p6.x = sbox1_p2_[0]; p6.y = sbox1_p2_[1]; p6.z = sbox1_p2_[2] + sbox1_high_;
    p7.x = sbox1_p3_[0]; p7.y = sbox1_p3_[1]; p7.z = sbox1_p3_[2] + sbox1_high_;

    marker1.points.push_back(p0);    marker1.points.push_back(p1);
    marker1.points.push_back(p1);    marker1.points.push_back(p2);
    marker1.points.push_back(p2);    marker1.points.push_back(p3);
    marker1.points.push_back(p3);    marker1.points.push_back(p0);

    marker1.points.push_back(p4);    marker1.points.push_back(p5);
    marker1.points.push_back(p5);    marker1.points.push_back(p6);
    marker1.points.push_back(p6);    marker1.points.push_back(p7);
    marker1.points.push_back(p7);    marker1.points.push_back(p4);

    marker1.points.push_back(p0);    marker1.points.push_back(p4);
    marker1.points.push_back(p1);    marker1.points.push_back(p5);
    marker1.points.push_back(p2);    marker1.points.push_back(p6);
    marker1.points.push_back(p3);    marker1.points.push_back(p7);

    marker1.color.g = 1.0;
    marker1.color.a = 0.5;
    search_bbox1_pub_.publish(marker1);

    // //Waypoint Pub
    // geometry_msgs::PointStamped center_point_msg;

    // // 设置PointStamped消息的时间戳和参考坐标系
    // center_point_msg.header.stamp = pc_stamp_;
    // center_point_msg.header.frame_id = world_frame_;

    // // 设置PointStamped消息的坐标值
    // center_point_msg.point.x = center_p_world_[0];
    // center_point_msg.point.y = center_p_world_[1];
    // center_point_msg.point.z = center_p_world_[2];

    // // 发布中心点坐标
    // object_waypoints_pub.publish(center_point_msg);
}

void PointcloudObjectTracker::calculateSearchBox2(const Eigen::Vector3d &p_target) {
    visualization_msgs::Marker marker1;

    marker1.header.frame_id = world_frame_;
    marker1.header.stamp = pc_stamp_;
    marker1.type = visualization_msgs::Marker::LINE_LIST;
    marker1.action = visualization_msgs::Marker::ADD;
    marker1.pose.orientation.w = 1.0;
    marker1.scale.x = 0.03;

    std::cout<<"robot_odom_p:"<<robot_odom_p_<<std::endl;
    std::cout<<"p_target:"<<p_target<<std::endl;
    Eigen::Vector3d robot2object_vec(p_target[0] - robot_odom_p_[0], p_target[1] - robot_odom_p_[1], 0);
    robot2object_vec.normalize();
    Eigen::Vector3d robot2object_vertical_vec(robot2object_vec[1], -robot2object_vec[0], 0);

    sbox1_p0_ = p_target + sbox2_behind_ * robot2object_vec + 0.5 * sbox2_length_ * robot2object_vertical_vec;
    sbox1_p1_ = p_target - sbox2_front_  * robot2object_vec + 0.5 * sbox2_length_ * robot2object_vertical_vec;
    sbox1_p2_ = p_target - sbox2_front_  * robot2object_vec - 0.5 * sbox2_length_ * robot2object_vertical_vec;
    sbox1_p3_ = p_target + sbox2_behind_ * robot2object_vec - 0.5 * sbox2_length_ * robot2object_vertical_vec;
    sbox_low_ = sbox1_p0_[2] - sbox2_low_;
    sbox_high_ = sbox1_p0_[2] + sbox2_high_;

    geometry_msgs::Point p0, p1, p2, p3, p4, p5, p6, p7;
    p0.x = sbox1_p0_[0]; p0.y = sbox1_p0_[1]; p0.z = sbox1_p0_[2] - sbox2_low_;
    p1.x = sbox1_p1_[0]; p1.y = sbox1_p1_[1]; p1.z = sbox1_p1_[2] - sbox2_low_;
    p2.x = sbox1_p2_[0]; p2.y = sbox1_p2_[1]; p2.z = sbox1_p2_[2] - sbox2_low_;
    p3.x = sbox1_p3_[0]; p3.y = sbox1_p3_[1]; p3.z = sbox1_p3_[2] - sbox2_low_;
    p4.x = sbox1_p0_[0]; p4.y = sbox1_p0_[1]; p4.z = sbox1_p0_[2] + sbox2_high_;
    p5.x = sbox1_p1_[0]; p5.y = sbox1_p1_[1]; p5.z = sbox1_p1_[2] + sbox2_high_;
    p6.x = sbox1_p2_[0]; p6.y = sbox1_p2_[1]; p6.z = sbox1_p2_[2] + sbox2_high_;
    p7.x = sbox1_p3_[0]; p7.y = sbox1_p3_[1]; p7.z = sbox1_p3_[2] + sbox2_high_;

    marker1.points.push_back(p0);    marker1.points.push_back(p1);
    marker1.points.push_back(p1);    marker1.points.push_back(p2);
    marker1.points.push_back(p2);    marker1.points.push_back(p3);
    marker1.points.push_back(p3);    marker1.points.push_back(p0);

    marker1.points.push_back(p4);    marker1.points.push_back(p5);
    marker1.points.push_back(p5);    marker1.points.push_back(p6);
    marker1.points.push_back(p6);    marker1.points.push_back(p7);
    marker1.points.push_back(p7);    marker1.points.push_back(p4);

    marker1.points.push_back(p0);    marker1.points.push_back(p4);
    marker1.points.push_back(p1);    marker1.points.push_back(p5);
    marker1.points.push_back(p2);    marker1.points.push_back(p6);
    marker1.points.push_back(p3);    marker1.points.push_back(p7);

    marker1.color.r = 1.0;
    marker1.color.a = 0.5;
    search_bbox_pub_.publish(marker1);
}
}
