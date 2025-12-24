#pragma once
//ROS
#include "ros/ros.h"
#include "ros/console.h"
//Eigen
#include <eigen3/Eigen/Dense>

namespace pointcloud_object_tracker {
class EKF
{
    public:
        EKF();
        virtual ~EKF(){}
        void prediction();
        void update( double observation );
        Eigen::Vector2d getState();
        void initialization(ros::NodeHandle& nodeHandle);
        void resetEKF( double delta_t, double observation );
        void printParameters();
    
    private:
        ros::NodeHandle nh_;

        Eigen::Vector2d state_; // p v
        Eigen::Matrix2d P_, F_, Q_;
        Eigen::RowVector2d H_;
        double R_;
        double p_noise_prediction_, v_noise_prediction_;
        double noise_observation_;
        double p_prior_var_, v_prior_var_;
};
}