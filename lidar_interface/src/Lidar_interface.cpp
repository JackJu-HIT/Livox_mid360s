#include "Lidar_interface.h"

#include <cstdio>
#include <cstring>
#include <iostream>
#include <utility>

namespace mid360s
{
    namespace
    {
        constexpr std::size_t kMaxQueuedFrames = 10;
        constexpr std::size_t kMaxQueuedImuSamples = 10000;
        constexpr uint8_t kMid360LineCount = 4;
        constexpr uint8_t kTimestampTypeGptpOrPtp = 1;
        constexpr uint8_t kTimestampTypeGps = 2;

        bool IsSynchronizedTimestamp(const LivoxLidarEthernetPacket *data)
        {
            return data->time_type == kTimestampTypeGptpOrPtp ||
                   data->time_type == kTimestampTypeGps;
        }

        uint64_t GetPacketTimestampNs(const LivoxLidarEthernetPacket *data)
        {
            if (IsSynchronizedTimestamp(data))
            {
                uint64_t timestamp_ns = 0;
                std::memcpy(&timestamp_ns, data->timestamp, sizeof(timestamp_ns));
                return timestamp_ns;
            }

            return static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch())
                    .count());
        }
    }

    Lidar_interface::Lidar_interface(std::chrono::milliseconds frame_period)
        : frame_period_(frame_period)
    {
    }

    Lidar_interface::~Lidar_interface()
    {
        Stop();
    }

    bool Lidar_interface::Init(const std::string &config_path)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (initialized_)
            {
                return true;
            }
            stopped_ = false;
            frame_started_ = false;
            ready_frames_.clear();
            ready_imu_samples_.clear();
            current_frame_ = PointCloudFrame{};
            initialized_ = true;
        }

        // Only register point-cloud and IMU data callbacks.
        SetLivoxLidarPointCloudCallBack(
            &Lidar_interface::PointCloudCallback, this);
        SetLivoxLidarImuDataCallback(
            &Lidar_interface::ImuDataCallback, this);

        if (!LivoxLidarSdkInit(config_path.c_str()))
        {
            std::fprintf(stderr, "Livox SDK2 init failed: %s\n",
                         config_path.c_str());
            SetLivoxLidarPointCloudCallBack(nullptr, nullptr);
            SetLivoxLidarImuDataCallback(nullptr, nullptr);
            LivoxLidarSdkUninit();

            std::lock_guard<std::mutex> lock(mutex_);
            initialized_ = false;
            stopped_ = true;
            frame_ready_.notify_all();
            return false;
        }

        std::cout << "Livox SDK2 initialized, frame period: "
                  << frame_period_.count() << " ms" << std::endl;
        return true;
    }

    void Lidar_interface::Stop()
    {
        bool should_uninit = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            should_uninit = initialized_;
            initialized_ = false;
        }

        if (should_uninit)
        {
            LivoxLidarSdkUninit();
            SetLivoxLidarPointCloudCallBack(nullptr, nullptr);
            SetLivoxLidarImuDataCallback(nullptr, nullptr);
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            FinishCurrentFrameLocked();
            stopped_ = true;
        }
        frame_ready_.notify_all();
    }

    bool Lidar_interface::getImuDataAndLidarData(
        PointCloudFrame &frame, std::vector<ImuSample> &imu_samples,
        std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!frame_ready_.wait_for(lock, timeout, [this]
                                   { return !ready_frames_.empty() || stopped_; }))
        {
            return false;
        }
        if (ready_frames_.empty())
        {
            return false;
        }

        frame = std::move(ready_frames_.front());
        ready_frames_.pop_front();
        imu_samples.clear();
        imu_samples.reserve(ready_imu_samples_.size());
        while (!ready_imu_samples_.empty())
        {
            imu_samples.push_back(std::move(ready_imu_samples_.front()));
            ready_imu_samples_.pop_front();
        }
        return true;
    }

    void Lidar_interface::PointCloudCallback(
        uint32_t, const uint8_t, LivoxLidarEthernetPacket *data,
        void *client_data)
    {
        Lidar_interface *lidar = static_cast<Lidar_interface *>(client_data);
        if (lidar == nullptr || data == nullptr || data->dot_num == 0 ||
            data->data_type != kLivoxLidarCartesianCoordinateHighData)
        {
            return;
        }

        const LivoxLidarCartesianHighRawPoint *raw =
            reinterpret_cast<const LivoxLidarCartesianHighRawPoint *>(data->data);
        const auto arrival_time = std::chrono::steady_clock::now();
        const auto wall_time = std::chrono::system_clock::now();
        const bool timestamp_is_synced = IsSynchronizedTimestamp(data);
        // std::cout << " timestamp_is_synced =" << timestamp_is_synced << std::endl;
        const uint64_t packet_time_ns = GetPacketTimestampNs(data);
        const auto frame_stamp = timestamp_is_synced
                                     ? std::chrono::system_clock::time_point(
                                           std::chrono::nanoseconds(packet_time_ns))
                                     : wall_time;
        const uint64_t point_interval_ns =
            static_cast<uint64_t>(data->time_interval) * 100 / data->dot_num;

        std::lock_guard<std::mutex> lock(lidar->mutex_);
        if (!lidar->frame_started_)
        {
            lidar->frame_started_ = true;
            lidar->frame_start_ = arrival_time;
            lidar->current_frame_.sequence = lidar->next_sequence_++;
            lidar->current_frame_.timebase_ns = packet_time_ns;
            lidar->current_frame_.stamp = frame_stamp;
        }
        else if (arrival_time - lidar->frame_start_ >= lidar->frame_period_)
        {
            lidar->FinishCurrentFrameLocked();
            lidar->frame_started_ = true;
            lidar->frame_start_ = arrival_time;
            lidar->current_frame_.sequence = lidar->next_sequence_++;
            lidar->current_frame_.timebase_ns = packet_time_ns;
            lidar->current_frame_.stamp = frame_stamp;
        }

        lidar->current_frame_.points.reserve(
            lidar->current_frame_.points.size() + data->dot_num);
        for (uint16_t i = 0; i < data->dot_num; ++i)
        {
            LidarPoint point;
            point.x_m = static_cast<float>(raw[i].x) / 1000.0F;
            point.y_m = static_cast<float>(raw[i].y) / 1000.0F;
            point.z_m = static_cast<float>(raw[i].z) / 1000.0F;
            point.reflectivity = raw[i].reflectivity;
            point.tag = raw[i].tag;
            point.line = static_cast<uint8_t>(i % kMid360LineCount);

            const uint64_t point_time_ns =
                packet_time_ns + static_cast<uint64_t>(i) * point_interval_ns;
            if (point_time_ns >= lidar->current_frame_.timebase_ns)
            {
                point.offset_time_ns = static_cast<uint32_t>(
                    point_time_ns - lidar->current_frame_.timebase_ns);
            }

            lidar->current_frame_.points.push_back(point);
        }
    }

    void Lidar_interface::ImuDataCallback(
        uint32_t, const uint8_t, LivoxLidarEthernetPacket *data,
        void *client_data)
    {
        Lidar_interface *lidar = static_cast<Lidar_interface *>(client_data);
        if (lidar == nullptr || data == nullptr || data->dot_num == 0 ||
            data->data == nullptr)
        {
            return;
        }

        const LivoxLidarImuRawPoint *raw =
            reinterpret_cast<const LivoxLidarImuRawPoint *>(data->data);
        const bool timestamp_is_synced = IsSynchronizedTimestamp(data);
        const uint64_t imu_time_ns = GetPacketTimestampNs(data);
        std::lock_guard<std::mutex> lock(lidar->mutex_);
        ImuSample imu;
        imu.valid = true;
        imu.time_ns = imu_time_ns;
        imu.stamp = timestamp_is_synced
                        ? std::chrono::system_clock::time_point(
                              std::chrono::nanoseconds(imu_time_ns))
                        : std::chrono::system_clock::now();
        imu.gyro_x = raw[0].gyro_x;
        imu.gyro_y = raw[0].gyro_y;
        imu.gyro_z = raw[0].gyro_z;
        imu.acc_x = raw[0].acc_x;
        imu.acc_y = raw[0].acc_y;
        imu.acc_z = raw[0].acc_z;

        lidar->ready_imu_samples_.push_back(std::move(imu));
        if (lidar->ready_imu_samples_.size() > kMaxQueuedImuSamples)
        {
            lidar->ready_imu_samples_.pop_front();
        }
    }

    void Lidar_interface::FinishCurrentFrameLocked()
    {
        if (!current_frame_.points.empty())
        {
            ready_frames_.push_back(std::move(current_frame_));
            if (ready_frames_.size() > kMaxQueuedFrames)
            {
                ready_frames_.pop_front();
            }
            frame_ready_.notify_one();
        }
        current_frame_ = PointCloudFrame{};
        frame_started_ = false;
    }
}
