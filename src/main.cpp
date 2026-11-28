#include "Lidar_interface.h"

#include <chrono>
#include <csignal>
#include <iostream>
#include <vector>

namespace
{
    volatile std::sig_atomic_t stop_requested = 0;

    void HandleSignal(int)
    {
        stop_requested = 1;
    }
}

int main(int argc, char **argv)
{
    const std::string config_path =
        argc > 1 ? argv[1]
                 : "/home/juchunyu/Laser_mid/Livox_mid360s/src/"
                   "mid360s_config_juchunyu.json";

    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    mid360s::Lidar_interface lidar(std::chrono::milliseconds(100));
    if (!lidar.Init(config_path))
    {
        return 1;
    }

    std::cout << "Reading 100 ms point-cloud frames. Press Ctrl+C to stop."
              << std::endl;
    while (!stop_requested)
    {
        mid360s::PointCloudFrame frame;
        std::vector<mid360s::ImuSample> imu_samples;
        if (!lidar.getImuDataAndLidarData(
                frame, imu_samples, std::chrono::milliseconds(250)))
        {
            continue;
        }

        std::cout << "Frame " << frame.sequence << ": " << frame.points.size()
                  << " points, timebase_ns=" << frame.timebase_ns << std::endl;
        const std::size_t points_to_print =
            frame.points.size() < 8 ? frame.points.size() : 8;
        for (std::size_t i = 0; i < points_to_print; ++i)
        {
            const mid360s::LidarPoint &point = frame.points[i];
            std::cout << "  point[" << i << "] xyz(m)= (" << point.x_m
                      << ", " << point.y_m << ", " << point.z_m
                      << "), reflectivity="
                      << static_cast<unsigned>(point.reflectivity)
                      << ", line=" << static_cast<unsigned>(point.line)
                      << ", offset_time_ns=" << point.offset_time_ns
                      << std::endl;
        }
        std::cout << "  IMU samples=" << imu_samples.size();
        if (!imu_samples.empty())
        {
            const mid360s::ImuSample &imu = imu_samples.back();
            std::cout << "; last IMU time_ns=" << imu.time_ns
                      << " gyro=(" << imu.gyro_x << ", " << imu.gyro_y
                      << ", " << imu.gyro_z << ") acc=(" << imu.acc_x
                      << ", " << imu.acc_y << ", " << imu.acc_z << ")";
        }
        std::cout << std::endl;
    }

    lidar.Stop();
    std::cout << "Stopped Livox SDK2." << std::endl;
    return 0;
}
