#include "Detection_node.h"
int main(int argc, char *argv[])
{
    //ROSinitialize
    ROS_INFO("Opencv version: %s\n", CV_VERSION);
    ros::init(argc,argv,"yolov8_track_location");
    ros::NodeHandle nh;

    YOLOv8Detector Yolov8(nh);
    ros::spin();

    ROS_ERROR("************************************");
    ROS_ERROR("The yolov8_track_node is dead!!!");
    ROS_ERROR("************************************");

    cv::destroyAllWindows();
    return 0;
}