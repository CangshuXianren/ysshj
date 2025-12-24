#include "pointcloud_object_tracker/EKF.h"

namespace pointcloud_object_tracker {

EKF::EKF() {}

void EKF::initialization(ros::NodeHandle& nodeHandle) {
    nh_ = nodeHandle;
    nh_.getParam("ekf/p_noise_prediction", p_noise_prediction_);
    nh_.getParam("ekf/v_noise_prediction", v_noise_prediction_);
    nh_.getParam("ekf/noise_observation", noise_observation_);
    nh_.getParam("ekf/p_prior_var", p_prior_var_);
    nh_.getParam("ekf/v_prior_var", v_prior_var_);

    // printParameters();
}

void EKF::printParameters() {
    ROS_INFO("p_noise_prediction_ = %f", p_noise_prediction_);
    ROS_INFO("v_noise_prediction = %f", v_noise_prediction_);
}
void EKF::resetEKF( double delta_t, double observation )
{
    std::cout << "reset EKF !!!" << std::endl;
    state_[0] = observation;
    state_[1] = 0; 
    Q_ << p_noise_prediction_, 0,
          0, v_noise_prediction_;
    F_ << 1, delta_t, 
          0, 1;
    R_ = noise_observation_;
    P_ << p_prior_var_, 0,
          0, v_prior_var_;
    H_ << 1, 0;
}

void EKF::prediction()
{
    state_ = F_ * state_;
    P_ = F_ * P_ * F_.transpose() + Q_;
}

void EKF::update( double observation )
{
    Eigen::Vector2d K = P_ * H_.transpose() / ( H_ * P_ * H_.transpose() + R_ );
    state_ = state_ + K * ( observation - H_ * state_ );
    P_ = ( Eigen::Matrix2d::Identity() - K * H_ ) * P_;
}

Eigen::Vector2d EKF::getState()
{
    return state_;
}
}