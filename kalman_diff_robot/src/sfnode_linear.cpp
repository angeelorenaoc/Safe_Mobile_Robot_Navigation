#include "kalman_diff_robot/sfnode_linear.hpp"

#include <chrono>

using namespace std::chrono_literals;

SensorFusionNode::SensorFusionNode()
: Node("sensor_fusion_node")
{
    //Determinar si se implementa o no la suscripción al dato de aceleración

    Eigen::VectorXd x0(5);

    odom_received_ = false;
    imu_received_ = false;
    torque_received_ = false;

    x0 <<
        0.0,
        0.0,
        0.0,
        0.0,
        0.0;

    Eigen::MatrixXd P0 =
        Eigen::MatrixXd::Identity(5,5);

    P0 *= 0.01;

    //----------------------------------------------------
    // Inicialización del filtro
    //----------------------------------------------------

    kf_.initialize(
        model_.getA(),
        model_.getB(),
        model_.getQ());

    kf_.setState(x0);
    kf_.setCovariance(P0);
    u_.setZero();
    sigma_gyro = 5e-4;

    //----------------------------------------------------
    // Suscriptor de odometría
    //----------------------------------------------------

    odom_sub_ =
        this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/Odometria",
            10,
            std::bind(
                &SensorFusionNode::odomCallback,
                this,
                std::placeholders::_1));

    //----------------------------------------------------
    // Suscriptor IMU
    //----------------------------------------------------

    gyro_sub_ =
        create_subscription<
            sensor_msgs::msg::Imu>(
            "/camera/camera/gyro/sample",
            10,
            std::bind(
                &SensorFusionNode::imuCallback,
                this,
                std::placeholders::_1));

    //----------------------------------------------------
    // Suscriptor de torques
    //----------------------------------------------------

    torque_sub_ =
        this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/torque_motor",
            10,
            std::bind(
                &SensorFusionNode::torqueCallback,
                this,
                std::placeholders::_1));

    //----------------------------------------------------
    // Publicador
    //----------------------------------------------------

    odom_pub_ =
        this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/Odometria_kf",
            10);

    //----------------------------------------------------
    // Timer del filtro
    //----------------------------------------------------

    timer_ =
        this->create_wall_timer(
            5ms,
            std::bind(
                &SensorFusionNode::timerCallback,
                this));

    //----------------------------------------------------
    // Mensajes de información
    //----------------------------------------------------

    RCLCPP_INFO(
        this->get_logger(),
        "Sensor Fusion Node initialized");

}

void SensorFusionNode::odomCallback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if(msg->data.size() < 5)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "Invalid odometry message.");
        return;
    }

    Eigen::VectorXd z(5);

    z << msg->data[0],
         msg->data[1],
         msg->data[2],
         msg->data[3],
         msg->data[4];

    //----------------------------------------------------
    // Primera medición
    //----------------------------------------------------

    if(!odom_received_)
    {
        kf_.setState(z);

        odom_received_ = true;

        RCLCPP_INFO(
            this->get_logger(),
            "First odometry received.");

        return;
    }

    //----------------------------------------------------
    // Corrección
    //----------------------------------------------------

    kf_.update(
        z,
        model_.getOdomC(),
        model_.getOdomR());
}

void SensorFusionNode::torqueCallback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if(msg->data.size() < 2)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "Invalid torque message.");
        return;
    }

    u_(0) = msg->data[0];
    u_(1) = msg->data[1];

    torque_received_ = true;
}

void SensorFusionNode::imuCallback(
    const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if(msg->angular_velocity_covariance[0] == -1.0)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "Angular velocity unavailable.");

        return;
    }

    imu_received_ = true;

    Eigen::VectorXd z(1);
    z << msg->angular_velocity.y;

    Eigen::MatrixXd C(1,5);
    C << 0, 0, 0, 0, 1;

    Eigen::MatrixXd R(1,1);
    R << sigma_gyro*sigma_gyro;

    kf_.update(z,C,R);
}

void SensorFusionNode::timerCallback()
{
    //----------------------------------------------------
    // Esperar inicialización
    //----------------------------------------------------

    if(!odom_received_)
        return;

    if(!torque_received_)
        return;

    //----------------------------------------------------
    // Predicción
    //----------------------------------------------------

    kf_.predict(u_);

    //----------------------------------------------------
    // Publicar estado estimado
    //----------------------------------------------------

    publishOdometry();
}

void SensorFusionNode::publishOdometry()
{
    Eigen::VectorXd state =
        kf_.getState();

    std_msgs::msg::Float64MultiArray msg;

    msg.data.resize(5);

    msg.data[0] = state(0);
    msg.data[1] = state(1);
    msg.data[2] = state(2);
    msg.data[3] = state(3);
    msg.data[4] = state(4);

    odom_pub_->publish(msg);
}