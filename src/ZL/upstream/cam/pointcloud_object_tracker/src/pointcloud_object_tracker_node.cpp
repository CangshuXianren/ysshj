#include "pointcloud_object_tracker/pointcloud_object_tracker.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "pointcloud_object_tracker");
    ros::NodeHandle nh("~");

    pointcloud_object_tracker::PointcloudObjectTracker tracker(nh);
    std::thread ekf_process{ &pointcloud_object_tracker::PointcloudObjectTracker::EKFProcess, &tracker };//thread调用成员函数引用，传入类指针引用
    ros::spin();

    ROS_ERROR("************************************");
    ROS_ERROR("The pointcloud_object_tracker node is dead!!!");
    ROS_ERROR("************************************");
    return 0;
}
//[master]
//[dev][dev]
//[dev] 2
//[dev] 3