#pragma once
#include <iostream>
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <ctime>

// #include <thread>
// #include <mutex>

#include "yolov8_lib.h"
#include "BYTETracker.h"

//ROSNODE
#include<ros/ros.h>
#include<cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include<geometry_msgs/PointStamped.h>
#include <quadrotor_msgs/BoundingBox.h>

class YOLOv8Detector
{
public:
    YOLOv8Detector(ros::NodeHandle& nh);
    virtual ~YOLOv8Detector(){};
    ros::NodeHandle nhPrivate = ros::NodeHandle("~");
    ros::Publisher detection_msg_pub;
    ros::Publisher detection_image_pub;
    ros::Subscriber sub;

private:

    float costthreshold;
    float scorethreshold;

    float confThreshold;
    float iouThreshold;
    float maskThreshold;
    bool imshow=true;

    std::string modelPath;
    std::string detection_msg_topic;
    std::string detection_image_topic;
    std::string input_image_topic;

    int input_width;
    int input_height;
    cv::Mat input_image;
    std::vector<int> trackClasses {0, 1, 2, 3, 5, 7};

    void Yolov8Detection(const sensor_msgs::ImageConstPtr &input_image_ros);
    bool isTrackingClass(int class_id);

    void bytetrack_run();
    
    int fps=30;
    
    BYTETracker bytetracker{nullptr};
    YoloDetecter predictor{nullptr};//用explicit YoloDetecter(std::nullptr_t){}声明的构造函数，用于类内声明的初始化
    std::vector<DetectResult> results;
};