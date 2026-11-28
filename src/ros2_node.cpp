#include "ros2_node.hpp"

#include <cstring>
#include <stdexcept>
#include <utility>
#include <vector>

rclcpp::Time LivoxMid360sNode::ToRosTime(uint64_t time_ns) const
{
    return rclcpp::Time(static_cast<int64_t>(time_ns), RCL_SYSTEM_TIME);
}

void LivoxMid360sNode::PublishAvailableData()
{
    mid360s::PointCloudFrame frame;
    std::vector<mid360s::ImuSample> imu_samples;
    if (!lidar_.getImuDataAndLidarData(
            frame, imu_samples, std::chrono::milliseconds(0)))
    {
        return;
    }

    livox_mid360s_interface::msg::CustomMsg lidar_msg;
    lidar_msg.header.frame_id = frame_id_;
    lidar_msg.header.stamp = ToRosTime(frame.timebase_ns);
    lidar_msg.timebase = frame.timebase_ns;
    lidar_msg.point_num = static_cast<uint32_t>(frame.points.size());
    lidar_msg.lidar_id = 0;
    lidar_msg.points.reserve(frame.points.size());

    for (const mid360s::LidarPoint &source_point : frame.points)
    {
        livox_mid360s_interface::msg::CustomPoint point;
        point.offset_time = source_point.offset_time_ns;
        point.x = source_point.x_m;
        point.y = source_point.y_m;
        point.z = source_point.z_m;
        point.reflectivity = source_point.reflectivity;
        point.tag = source_point.tag;
        point.line = source_point.line;
        lidar_msg.points.push_back(std::move(point));
    }
    lidar_publisher_->publish(lidar_msg);

    sensor_msgs::msg::PointCloud2 pointcloud2_msg;
    pointcloud2_msg.header = lidar_msg.header;
    pointcloud2_msg.height = 1;
    pointcloud2_msg.width = lidar_msg.point_num;
    pointcloud2_msg.is_bigendian = false;
    pointcloud2_msg.is_dense = true;
    pointcloud2_msg.fields.resize(7);

    const char *field_names[] = {
        "x", "y", "z", "intensity", "tag", "line", "timestamp"};
    const uint32_t field_offsets[] = {0, 4, 8, 12, 16, 17, 18};
    const uint8_t field_types[] = {
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::FLOAT64};
    for (std::size_t i = 0; i < pointcloud2_msg.fields.size(); ++i)
    {
        pointcloud2_msg.fields[i].name = field_names[i];
        pointcloud2_msg.fields[i].offset = field_offsets[i];
        pointcloud2_msg.fields[i].count = 1;
        pointcloud2_msg.fields[i].datatype = field_types[i];
    }

    constexpr uint32_t point_step = 26;
    pointcloud2_msg.point_step = point_step;
    pointcloud2_msg.row_step = point_step * pointcloud2_msg.width;
    pointcloud2_msg.data.resize(pointcloud2_msg.row_step);
    for (std::size_t i = 0; i < frame.points.size(); ++i)
    {
        const mid360s::LidarPoint &point = frame.points[i];
        uint8_t *destination = pointcloud2_msg.data.data() + i * point_step;
        const float intensity = static_cast<float>(point.reflectivity);
        const double timestamp_ns = static_cast<double>(
            frame.timebase_ns + point.offset_time_ns);
        std::memcpy(destination + 0, &point.x_m, sizeof(float));
        std::memcpy(destination + 4, &point.y_m, sizeof(float));
        std::memcpy(destination + 8, &point.z_m, sizeof(float));
        std::memcpy(destination + 12, &intensity, sizeof(float));
        std::memcpy(destination + 16, &point.tag, sizeof(uint8_t));
        std::memcpy(destination + 17, &point.line, sizeof(uint8_t));
        std::memcpy(destination + 18, &timestamp_ns, sizeof(double));
    }
    pointcloud2_publisher_->publish(pointcloud2_msg);

    for (const mid360s::ImuSample &source_imu : imu_samples)
    {
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.frame_id = frame_id_;
        imu_msg.header.stamp = ToRosTime(source_imu.time_ns);
        imu_msg.orientation_covariance[0] = -1.0;
        imu_msg.angular_velocity.x = source_imu.gyro_x;
        imu_msg.angular_velocity.y = source_imu.gyro_y;
        imu_msg.angular_velocity.z = source_imu.gyro_z;
        imu_msg.linear_acceleration.x = source_imu.acc_x;
        imu_msg.linear_acceleration.y = source_imu.acc_y;
        imu_msg.linear_acceleration.z = source_imu.acc_z;
        imu_publisher_->publish(imu_msg);
    }

    RCLCPP_DEBUG(
        this->get_logger(),
        "Published frame %lu (%u points) and %zu IMU samples",
        static_cast<unsigned long>(frame.sequence),
        lidar_msg.point_num, imu_samples.size());
}

LivoxMid360sNode::LivoxMid360sNode()
    : Node("livox_mid360s_node"),
      lidar_(std::chrono::milliseconds(100))
{
    const std::string default_config_path =
        "/home/juchunyu/Laser_mid/Livox_mid360s/src/"
        "mid360s_config_juchunyu.json";
    const std::string config_path = this->declare_parameter<std::string>(
        "config_path", default_config_path);
    frame_id_ = this->declare_parameter<std::string>(
        "frame_id", "livox_frame");

    lidar_publisher_ = this->create_publisher<
        livox_mid360s_interface::msg::CustomMsg>("/livox/lidar", 10);
    pointcloud2_publisher_ = this->create_publisher<
        sensor_msgs::msg::PointCloud2>("/livox/lidar/pointcloud2", 10);
    imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
        "/livox/imu", 100);

    if (!lidar_.Init(config_path))
    {
        throw std::runtime_error("Failed to initialize Livox SDK2");
    }

    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(5),
        [this]()
        {
            PublishAvailableData();
        });

    RCLCPP_INFO(this->get_logger(),
                "Publishing CustomMsg on /livox/lidar, PointCloud2 on "
                "/livox/lidar/pointcloud2, and Imu on /livox/imu");
}

LivoxMid360sNode::~LivoxMid360sNode()
{
    lidar_.Stop();
}
