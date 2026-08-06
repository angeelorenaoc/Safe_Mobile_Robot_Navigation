#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <Eigen/Dense>

#include "kalman_diff_robot/kalman_filter.hpp"
#include "kalman_diff_robot/robot_model.hpp"

class SensorFusionNode : public rclcpp::Node
{

public:

    SensorFusionNode();

private:

    //----------------------------------------
    // Callbacks
    //----------------------------------------

    void odomCallback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg);

    void imuCallback(
    const sensor_msgs::msg::Imu::SharedPtr msg);

    void torqueCallback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg);

    void timerCallback();
    void publishOdometry();

    //----------------------------------------
    // Kalman
    //----------------------------------------

    KalmanFilter kf_;

    RobotModel model_;
    bool odom_received_;
    bool imu_received_;
    bool torque_received_;
    float sigma_gyro;

    //----------------------------------------
    // Entrada del sistema
    //----------------------------------------

    Eigen::Vector2d u_;

    //----------------------------------------
    // Subscriptores
    //----------------------------------------

    rclcpp::Subscription<
        std_msgs::msg::Float64MultiArray>::SharedPtr
        odom_sub_;

    rclcpp::Subscription<
        sensor_msgs::msg::Imu>::SharedPtr
        gyro_sub_;

    rclcpp::Subscription<
        sensor_msgs::msg::Imu>::SharedPtr
        accel_sub_;

    rclcpp::Subscription<
        std_msgs::msg::Float64MultiArray>::SharedPtr
        torque_sub_;

    //----------------------------------------
    // Publicador
    //----------------------------------------

    rclcpp::Publisher<
    std_msgs::msg::Float64MultiArray>::SharedPtr
    odom_pub_;

    //----------------------------------------
    // Timer
    //----------------------------------------

    rclcpp::TimerBase::SharedPtr timer_;

};
