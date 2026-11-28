#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "Lidar_interface.h"
#include "livox_mid360s_interface/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class LivoxMid360sNode : public rclcpp::Node
{
private:
    mid360s::Lidar_interface lidar_;
    std::string frame_id_;
    rclcpp::Publisher<livox_mid360s_interface::msg::CustomMsg>::SharedPtr
        lidar_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pointcloud2_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    rclcpp::Time ToRosTime(uint64_t time_ns) const;
    void PublishAvailableData();

public:
    LivoxMid360sNode();
    ~LivoxMid360sNode() override;
};
