#include "kalman_diff_robot/sfnode_linear.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<SensorFusionNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}