#include "ros2_node.hpp"

#include <cstdio>
#include <memory>
#include <stdexcept>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        const auto node = std::make_shared<LivoxMid360sNode>();
        rclcpp::spin(node);
    }
    catch (const std::exception &exception)
    {
        std::fprintf(stderr, "Livox ROS2 node failed: %s\n", exception.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
