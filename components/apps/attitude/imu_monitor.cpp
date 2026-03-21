#include "attitude/imu_monitor.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

#include "sensors.h"

#include "location/gnss_monitor.h"

#include "data_publisher/data_publisher.hpp"
#include "gnss_data_parser.h"
#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kImuMonitorLogTag[] = "imu_monitor";
constexpr float kComplementaryAlpha = 0.98f;
constexpr float kDefaultDeltaTimeSec = 0.01f;
constexpr float kRadToDeg = 57.2957795f;
constexpr float kGnssHeadingMinSpeedKph = 2.0f;
constexpr float kYawGainMin = 0.04f;
constexpr float kYawGainMax = 0.35f;
constexpr float kYawGainMaxSpeedKph = 28.0f;
constexpr auto kSampleInterval = std::chrono::milliseconds(10);
constexpr auto kReadFailureBackoff = std::chrono::milliseconds(20);

float normalizeAngleDeg(const float angle_deg)
{
    float normalized = std::fmod(angle_deg, 360.0f);
    if (normalized < 0.0f)
    {
        normalized += 360.0f;
    }

    return normalized;
}

float shortestAngleDiffDeg(const float target_deg, const float current_deg)
{
    float diff = normalizeAngleDeg(target_deg) - normalizeAngleDeg(current_deg);
    if (diff > 180.0f)
    {
        diff -= 360.0f;
    }
    else if (diff < -180.0f)
    {
        diff += 360.0f;
    }

    return diff;
}

float getAdaptiveYawGain(const float speed_kph)
{
    if (speed_kph <= kGnssHeadingMinSpeedKph)
    {
        return 0.0f;
    }

    if (speed_kph >= kYawGainMaxSpeedKph)
    {
        return kYawGainMax;
    }

    const float ratio = (speed_kph - kGnssHeadingMinSpeedKph)
        / (kYawGainMaxSpeedKph - kGnssHeadingMinSpeedKph);
    return kYawGainMin + ratio * (kYawGainMax - kYawGainMin);
}
}  // namespace

namespace Attitude
{
class ImuMonitor::Impl
{
    public:
        using DataSubscriber = ImuMonitor::DataSubscriber;
        using SubscriptionId = ImuMonitor::SubscriptionId;

        Impl()
            : worker_thread_()
            , stop_flag_(true)
            , running_(false)
            , latest_data_mutex_()
            , latest_data_()
            , data_publisher_(std::make_unique<Publisher<ImuData>>())
            , orientation_state_mutex_()
            , orientation_initialized_(false)
            , roll_deg_(0.0f)
            , pitch_deg_(0.0f)
            , yaw_deg_(0.0f)
            , last_timestamp_us_(0)
            , gnss_state_mutex_()
            , has_gnss_heading_(false)
            , gnss_heading_deg_(0.0f)
            , gnss_speed_kph_(0.0f)
            , gnss_subscription_id_(Location::GNSSMonitor::kInvalidSubscriptionId)
        {
            gnss_subscription_id_ = Location::GNSSMonitor::instance().subscribe(
                [this](const Location::GNSSData &data) {
                    updateGnssState(data);
                });

            if (!start())
            {
                PLATFORM_LOGE(kImuMonitorLogTag, "Failed to start IMU monitor.");
            }
        }

        ~Impl()
        {
            stop();

            if (gnss_subscription_id_ != Location::GNSSMonitor::kInvalidSubscriptionId)
            {
                (void)Location::GNSSMonitor::instance().unsubscribe(gnss_subscription_id_);
                gnss_subscription_id_ = Location::GNSSMonitor::kInvalidSubscriptionId;
            }
        }

        SubscriptionId subscribe(DataSubscriber subscriber)
        {
            if (!data_publisher_)
            {
                return ImuMonitor::kInvalidSubscriptionId;
            }

            return data_publisher_->subscribe(std::move(subscriber));
        }

        bool unsubscribe(const SubscriptionId subscription_id)
        {
            if (!data_publisher_)
            {
                return false;
            }

            return data_publisher_->unsubscribe(subscription_id);
        }

        std::optional<ImuData> getLatestData() const
        {
            std::lock_guard<std::mutex> lock(latest_data_mutex_);
            return latest_data_;
        }

        bool isRunning() const
        {
            return running_.load(std::memory_order_relaxed);
        }

    private:
        bool start()
        {
            if (running_.load(std::memory_order_acquire))
            {
                return true;
            }

            if (imu_dev_init(IMU_DEV_0) != 0)
            {
                PLATFORM_LOGE(kImuMonitorLogTag, "Failed to initialize IMU device.");
                return false;
            }

            {
                std::lock_guard<std::mutex> lock(orientation_state_mutex_);
                orientation_initialized_ = false;
                roll_deg_ = 0.0f;
                pitch_deg_ = 0.0f;
                yaw_deg_ = 0.0f;
                last_timestamp_us_ = 0;
            }

            stop_flag_.store(false, std::memory_order_release);
            worker_thread_ = std::thread(&Impl::samplingLoop, this);
            running_.store(true, std::memory_order_release);
            PLATFORM_LOGI(kImuMonitorLogTag, "IMU monitor started.");
            return true;
        }

        void stop()
        {
            if (!running_.load(std::memory_order_acquire))
            {
                return;
            }

            stop_flag_.store(true, std::memory_order_release);
            if (worker_thread_.joinable())
            {
                worker_thread_.join();
            }

            imu_dev_deinit(IMU_DEV_0);
            running_.store(false, std::memory_order_release);
            PLATFORM_LOGI(kImuMonitorLogTag, "IMU monitor stopped.");
        }

        void samplingLoop()
        {
            while (!stop_flag_.load(std::memory_order_acquire))
            {
                ImuRawSample raw_sample = {};
                if (imu_dev_read_sample(IMU_DEV_0, &raw_sample) != 0)
                {
                    std::this_thread::sleep_for(kReadFailureBackoff);
                    continue;
                }

                ImuData data;
                data.timestamp = std::chrono::steady_clock::now();
                std::copy_n(raw_sample.accel_mps2, 3, data.acceleration_mps2.begin());
                std::copy_n(raw_sample.gyro_dps, 3, data.angular_velocity_dps.begin());
                data.temperature_c = raw_sample.temperature_c;
                data.pressure_pa = raw_sample.pressure_pa;
                data.pressure_valid = (raw_sample.pressure_valid != 0);

                updateOrientation(data.acceleration_mps2,
                                  data.angular_velocity_dps,
                                  raw_sample.timestamp_us,
                                  &data);

                {
                    std::lock_guard<std::mutex> lock(latest_data_mutex_);
                    latest_data_ = data;
                }

                if (data_publisher_)
                {
                    data_publisher_->publish(data);
                }

                std::this_thread::sleep_for(kSampleInterval);
            }
        }

        void updateOrientation(const std::array<float, 3> &accel_mps2,
                               const std::array<float, 3> &gyro_dps,
                               const int64_t timestamp_us,
                               ImuData *data)
        {
            if (data == nullptr)
            {
                return;
            }

            const float accel_roll_deg = std::atan2(accel_mps2[1], accel_mps2[2]) * kRadToDeg;
            const float accel_pitch_deg = std::atan2(-accel_mps2[0],
                                                      std::sqrt(accel_mps2[1] * accel_mps2[1]
                                                              + accel_mps2[2] * accel_mps2[2]))
                                          * kRadToDeg;

            float output_roll = 0.0f;
            float output_pitch = 0.0f;
            float output_yaw = 0.0f;

            {
                std::lock_guard<std::mutex> lock(orientation_state_mutex_);

                float delta_time_sec = kDefaultDeltaTimeSec;
                if (last_timestamp_us_ > 0 && timestamp_us > last_timestamp_us_)
                {
                    delta_time_sec = static_cast<float>(timestamp_us - last_timestamp_us_) / 1000000.0f;
                }
                last_timestamp_us_ = timestamp_us;

                if (!orientation_initialized_)
                {
                    roll_deg_ = accel_roll_deg;
                    pitch_deg_ = accel_pitch_deg;
                    yaw_deg_ = 0.0f;
                    orientation_initialized_ = true;
                }

                roll_deg_ += gyro_dps[0] * delta_time_sec;
                pitch_deg_ += gyro_dps[1] * delta_time_sec;
                yaw_deg_ += gyro_dps[2] * delta_time_sec;

                roll_deg_ = kComplementaryAlpha * roll_deg_ + (1.0f - kComplementaryAlpha) * accel_roll_deg;
                pitch_deg_ = kComplementaryAlpha * pitch_deg_ + (1.0f - kComplementaryAlpha) * accel_pitch_deg;

                output_roll = roll_deg_;
                output_pitch = pitch_deg_;
                output_yaw = normalizeAngleDeg(yaw_deg_);
                yaw_deg_ = output_yaw;
            }

            bool yaw_valid = false;
            if (fuseYawWithGnssHeading(&output_yaw))
            {
                yaw_valid = true;
                std::lock_guard<std::mutex> lock(orientation_state_mutex_);
                yaw_deg_ = output_yaw;
            }

            data->roll_deg = output_roll;
            data->pitch_deg = output_pitch;
            data->yaw_deg = output_yaw;
            data->yaw_valid = yaw_valid;
        }

        bool fuseYawWithGnssHeading(float *yaw_deg)
        {
            if (yaw_deg == nullptr)
            {
                return false;
            }

            float gnss_heading_deg = 0.0f;
            float gnss_speed_kph = 0.0f;
            {
                std::lock_guard<std::mutex> lock(gnss_state_mutex_);
                if (!has_gnss_heading_)
                {
                    return false;
                }

                gnss_heading_deg = gnss_heading_deg_;
                gnss_speed_kph = gnss_speed_kph_;
            }

            if (gnss_speed_kph < kGnssHeadingMinSpeedKph)
            {
                return false;
            }

            const float yaw_gain = getAdaptiveYawGain(gnss_speed_kph);
            if (yaw_gain <= 0.0f)
            {
                return false;
            }

            const float yaw_now = normalizeAngleDeg(*yaw_deg);
            const float yaw_diff = shortestAngleDiffDeg(gnss_heading_deg, yaw_now);
            const float fused_yaw = normalizeAngleDeg(yaw_now + yaw_gain * yaw_diff);
            *yaw_deg = fused_yaw;
            return true;
        }

        void updateGnssState(const Location::GNSSData& data)
        {
            std::lock_guard<std::mutex> lock(gnss_state_mutex_);
            has_gnss_heading_ = true;
            gnss_heading_deg_ = normalizeAngleDeg(static_cast<float>(data.true_track));
            gnss_speed_kph_ = static_cast<float>(data.speed_kph);
        }

    private:
        std::thread worker_thread_;
        std::atomic_bool stop_flag_;
        std::atomic_bool running_;

        mutable std::mutex latest_data_mutex_;
        std::optional<ImuData> latest_data_;

        std::unique_ptr<Publisher<ImuData>> data_publisher_;

        std::mutex orientation_state_mutex_;
        bool orientation_initialized_;
        float roll_deg_;
        float pitch_deg_;
        float yaw_deg_;
        int64_t last_timestamp_us_;

        std::mutex gnss_state_mutex_;
        bool has_gnss_heading_;
        float gnss_heading_deg_;
        float gnss_speed_kph_;
        Location::GNSSMonitor::SubscriptionId gnss_subscription_id_;
};

ImuMonitor::ImuMonitor()
    : impl_(std::make_unique<Impl>())
{
}

ImuMonitor::~ImuMonitor() = default;

ImuMonitor& ImuMonitor::instance()
{
    static ImuMonitor monitor;
    return monitor;
}

ImuMonitor::SubscriptionId ImuMonitor::subscribe(DataSubscriber subscriber)
{
    return impl_ ? impl_->subscribe(std::move(subscriber)) : kInvalidSubscriptionId;
}

bool ImuMonitor::unsubscribe(const SubscriptionId subscription_id)
{
    return impl_ ? impl_->unsubscribe(subscription_id) : false;
}

std::optional<ImuData> ImuMonitor::getLatestData() const
{
    return impl_ ? impl_->getLatestData() : std::nullopt;
}

bool ImuMonitor::isRunning() const
{
    return impl_ ? impl_->isRunning() : false;
}
}  // namespace Attitude
