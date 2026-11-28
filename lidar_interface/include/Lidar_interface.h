/**
 * @file      Lidar_interface.h
 * @brief     MID360s SDK interface
 * @author    juchunyu@qq.com
 */
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "livox_lidar_def.h"
#include "livox_lidar_api.h"

namespace mid360s
{
    struct LidarPoint
    {
        float x_m{0.0F};
        float y_m{0.0F};
        float z_m{0.0F};
        uint8_t reflectivity{0};
        uint8_t tag{0};
        uint8_t line{0};
        uint32_t offset_time_ns{0};
    };

    struct PointCloudFrame
    {
        uint64_t sequence{0};
        uint64_t timebase_ns{0};
        std::chrono::system_clock::time_point stamp;
        std::vector<LidarPoint> points;
    };

    struct ImuSample
    {
        bool valid{false};
        uint64_t time_ns{0};
        std::chrono::system_clock::time_point stamp;
        float gyro_x{0.0F};
        float gyro_y{0.0F};
        float gyro_z{0.0F};
        float acc_x{0.0F};
        float acc_y{0.0F};
        float acc_z{0.0F};
    };

    class Lidar_interface
    {
    private:
        const std::chrono::milliseconds frame_period_;
        std::mutex mutex_;
        std::condition_variable frame_ready_;
        bool initialized_{false};
        bool stopped_{false};
        bool frame_started_{false};
        std::chrono::steady_clock::time_point frame_start_;
        PointCloudFrame current_frame_;
        uint64_t next_sequence_{0};
        std::deque<PointCloudFrame> ready_frames_;
        std::deque<ImuSample> ready_imu_samples_;

        void FinishCurrentFrameLocked();

    public:
        explicit Lidar_interface(
            std::chrono::milliseconds frame_period = std::chrono::milliseconds(100));
        ~Lidar_interface();

        Lidar_interface(const Lidar_interface &) = delete;
        Lidar_interface &operator=(const Lidar_interface &) = delete;

        bool Init(const std::string &config_path);
        void Stop();

        // SDK callback entry points. client_data points to this interface.
        static void PointCloudCallback(uint32_t handle, const uint8_t dev_type,
                                       LivoxLidarEthernetPacket *data,
                                       void *client_data);
        static void ImuDataCallback(uint32_t handle, const uint8_t dev_type,
                                    LivoxLidarEthernetPacket *data,
                                    void *client_data);

        // Wait for one completed frame and drain the buffered IMU samples.
        bool getImuDataAndLidarData(
            PointCloudFrame &frame, std::vector<ImuSample> &imu_samples,
            std::chrono::milliseconds timeout = std::chrono::milliseconds(500));
    };
}
