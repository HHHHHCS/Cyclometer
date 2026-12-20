#include "attitude/imu_monitor.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <utility>

#include "esp_err.h"
#include "esp_pthread.h"

#include "attitude/ekf/attitude_ekf.h"
#include "sensors.h"

#include "data_publisher/data_publisher.hpp"
#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

namespace
{
constexpr char kImuMonitorLogTag[] = "imu_monitor";
constexpr auto kImuSampleInterval = std::chrono::milliseconds(10);
constexpr auto kImuReadFailureBackoff = std::chrono::milliseconds(20);
constexpr auto kMagSampleInterval = std::chrono::milliseconds(20);
constexpr auto kMagReadFailureBackoff = std::chrono::milliseconds(50);
/* Log one sensor/attitude line per second (100 x 10 ms IMU ticks). */
constexpr uint32_t kSampleLogDivider = 100;
constexpr auto kReadFailureLogInterval = std::chrono::seconds(5);
/* The IMU sampling/EKF worker and its magnetometer helper are C++ threads
 * with deep call paths and must not rely on the small global pthread default.
 * Configure only these two workers explicitly. */
constexpr size_t kImuWorkerStackSize = 8192;
constexpr size_t kMagWorkerStackSize = 8192;
constexpr const char *kImuWorkerThreadName = "imu_sampler";
constexpr const char *kMagWorkerThreadName = "imu_mag";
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
            , mag_worker_thread_()
            , stop_flag_(true)
            , running_(false)
            , latest_data_mutex_()
            , latest_data_()
            , data_publisher_(std::make_unique<Publisher<ImuData>>())
            , ekf_mutex_()
            , ekf_()
            , magnetometer_ready_(false)
            , last_magnetic_raw_{0, 0, 0}
            , last_magnetic_ut_{0.0f, 0.0f, 0.0f}
            , last_magnetic_valid_(false)
        {
            if (!start())
            {
                PLATFORM_LOGE(kImuMonitorLogTag, "Failed to start IMU monitor.");
            }
        }

        ~Impl()
        {
            stop();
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
            return running_.load(std::memory_order_acquire);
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

            /* The magnetometer is an optional aiding sensor: its failure must
             * not take down the accel/gyro attitude pipeline. */
            bool magnetometer_ready = mag_dev_init(MAG_DEV_0) == 0;
            if (!magnetometer_ready)
            {
                PLATFORM_LOGW(kImuMonitorLogTag,
                              "Magnetometer unavailable; attitude runs without MAG aiding.");
            }

            {
                std::lock_guard<std::mutex> lock(latest_data_mutex_);
                latest_data_ = ImuData{};
            }
            {
                std::lock_guard<std::mutex> lock(ekf_mutex_);
                ekf_.reset();
                magnetometer_ready_ = magnetometer_ready;
                last_magnetic_raw_ = {0, 0, 0};
                last_magnetic_ut_ = {0.0f, 0.0f, 0.0f};
                last_magnetic_valid_ = false;
            }

            stop_flag_.store(false, std::memory_order_release);

            /* esp_pthread_set_cfg() applies to the next pthread created by
             * this calling thread, so configure immediately before each
             * std::thread construction. */
            if (!configureNextThread(kImuWorkerThreadName, kImuWorkerStackSize))
            {
                imu_dev_deinit(IMU_DEV_0);
                if (magnetometer_ready)
                {
                    mag_dev_deinit(MAG_DEV_0);
                }
                return false;
            }
            worker_thread_ = std::thread(&Impl::imuSamplingLoop, this);

            if (magnetometer_ready)
            {
                if (configureNextThread(kMagWorkerThreadName, kMagWorkerStackSize))
                {
                    mag_worker_thread_ = std::thread(&Impl::magSamplingLoop, this);
                }
                else
                {
                    PLATFORM_LOGW(kImuMonitorLogTag,
                                  "Magnetometer worker pthread config failed; continuing without MAG aiding.");
                    magnetometer_ready = false;
                    {
                        std::lock_guard<std::mutex> lock(ekf_mutex_);
                        magnetometer_ready_ = false;
                    }
                    mag_dev_deinit(MAG_DEV_0);
                }
            }
            running_.store(true, std::memory_order_release);
            PLATFORM_LOGI(kImuMonitorLogTag,
                          "IMU monitor started (magnetometer_ready=%d, imu_stack=%u, mag_stack=%u).",
                          magnetometer_ready ? 1 : 0,
                          static_cast<unsigned>(kImuWorkerStackSize),
                          static_cast<unsigned>(kMagWorkerStackSize));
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
            const bool magnetometer_started = mag_worker_thread_.joinable();
            if (magnetometer_started)
            {
                mag_worker_thread_.join();
            }

            imu_dev_deinit(IMU_DEV_0);
            if (magnetometer_started)
            {
                mag_dev_deinit(MAG_DEV_0);
            }

            running_.store(false, std::memory_order_release);
            PLATFORM_LOGI(kImuMonitorLogTag, "IMU monitor stopped.");
        }

        void imuSamplingLoop()
        {
            uint32_t sample_count = 0;
            bool read_failure_logged = false;
            std::chrono::steady_clock::time_point last_read_failure_log;

            while (!stop_flag_.load(std::memory_order_acquire))
            {
                ImuRawSample raw_sample = {};
                if (imu_dev_read_sample(IMU_DEV_0, &raw_sample) != 0)
                {
                    const auto now = std::chrono::steady_clock::now();
                    if (!read_failure_logged
                        || (now - last_read_failure_log) >= kReadFailureLogInterval)
                    {
                        PLATFORM_LOGW(kImuMonitorLogTag,
                                      "IMU sample read failed; backing off %d ms.",
                                      static_cast<int>(kImuReadFailureBackoff.count()));
                        read_failure_logged = true;
                        last_read_failure_log = now;
                    }
                    std::this_thread::sleep_for(kImuReadFailureBackoff);
                    continue;
                }

                ImuData data;
                data.timestamp = std::chrono::steady_clock::now();
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    data.acceleration_mps2[axis] = raw_sample.accel_mps2[axis];
                    data.angular_velocity_dps[axis] = raw_sample.gyro_dps[axis];
                }
                data.temperature_c = raw_sample.temperature_c;
                data.pressure_pa = raw_sample.pressure_pa;
                data.pressure_valid = (raw_sample.pressure_valid != 0);

                Ekf::Estimate estimate;
                {
                    std::lock_guard<std::mutex> lock(ekf_mutex_);
                    (void)ekf_.updateImu(raw_sample.timestamp_us,
                                         data.angular_velocity_dps,
                                         data.acceleration_mps2);
                    estimate = ekf_.estimate();

                    data.magnetometer_ready = magnetometer_ready_;
                    data.magnetic_raw = last_magnetic_raw_;
                    data.magnetic_ut = last_magnetic_ut_;
                    data.magnetic_valid = last_magnetic_valid_;
                    data.mag_used = last_magnetic_valid_ && estimate.last_mag_accepted;
                }

                data.attitude_valid = estimate.valid;
                data.heading_referenced = estimate.heading_referenced;
                data.roll_deg = estimate.roll_deg;
                data.pitch_deg = estimate.pitch_deg;
                data.yaw_deg = estimate.yaw_deg;
                data.heading_deg = estimate.heading_deg;
                data.attitude_std_deg = estimate.attitude_std_deg;

                {
                    std::lock_guard<std::mutex> lock(latest_data_mutex_);
                    latest_data_ = data;
                }

                if (data_publisher_)
                {
                    data_publisher_->publish(data);
                }

                if ((sample_count % kSampleLogDivider) == 0)
                {
                    PLATFORM_LOGI(kImuMonitorLogTag,
                                  "IMU accel=(%.2f,%.2f,%.2f) gyro=(%.2f,%.2f,%.2f) "
                                  "att=(%.1f,%.1f,%.1f) valid=%d href=%d std=(%.1f,%.1f,%.1f) "
                                  "mag_ready=%d mag_used=%d mag_upd=%u mag_rej=%u accel_rej=%u",
                                  data.acceleration_mps2[0],
                                  data.acceleration_mps2[1],
                                  data.acceleration_mps2[2],
                                  data.angular_velocity_dps[0],
                                  data.angular_velocity_dps[1],
                                  data.angular_velocity_dps[2],
                                  data.roll_deg,
                                  data.pitch_deg,
                                  data.yaw_deg,
                                  data.attitude_valid ? 1 : 0,
                                  data.heading_referenced ? 1 : 0,
                                  data.attitude_std_deg[0],
                                  data.attitude_std_deg[1],
                                  data.attitude_std_deg[2],
                                  data.magnetometer_ready ? 1 : 0,
                                  data.mag_used ? 1 : 0,
                                  static_cast<unsigned>(estimate.mag_updates),
                                  static_cast<unsigned>(estimate.mag_rejections),
                                  static_cast<unsigned>(estimate.accel_rejections));
                }
                ++sample_count;

                std::this_thread::sleep_for(kImuSampleInterval);
            }
        }

        void magSamplingLoop()
        {
            bool read_failure_logged = false;
            bool first_valid_logged = false;
            std::chrono::steady_clock::time_point last_read_failure_log;

            while (!stop_flag_.load(std::memory_order_acquire))
            {
                MagRawSample sample = {};
                const int read_ret = mag_dev_read_sample(MAG_DEV_0, &sample);
                const int64_t timestamp_us = platformTimeNowUs();
                if (read_ret == 0 && sample.valid != 0 && sample.drdy != 0 && sample.overflow == 0)
                {
                    std::array<int16_t, 3> raw = {0, 0, 0};
                    std::array<float, 3> microtesla = {0.0f, 0.0f, 0.0f};
                    for (size_t axis = 0; axis < 3; ++axis)
                    {
                        raw[axis] = sample.raw[axis];
                        microtesla[axis] = sample.microtesla[axis];
                    }

                    bool accepted = false;
                    {
                        std::lock_guard<std::mutex> lock(ekf_mutex_);
                        last_magnetic_raw_ = raw;
                        last_magnetic_ut_ = microtesla;
                        last_magnetic_valid_ = true;
                        accepted = ekf_.updateMagnetometer(timestamp_us, microtesla);
                    }
                    if (!first_valid_logged)
                    {
                        PLATFORM_LOGI(kImuMonitorLogTag,
                                      "MAG samples available; first EKF update accepted=%d.",
                                      accepted ? 1 : 0);
                        first_valid_logged = true;
                    }
                    read_failure_logged = false;
                    std::this_thread::sleep_for(kMagSampleInterval);
                }
                else
                {
                    {
                        std::lock_guard<std::mutex> lock(ekf_mutex_);
                        last_magnetic_raw_ = {0, 0, 0};
                        last_magnetic_ut_ = {0.0f, 0.0f, 0.0f};
                        last_magnetic_valid_ = false;
                    }

                    const auto now = std::chrono::steady_clock::now();
                    if (!read_failure_logged
                        || (now - last_read_failure_log) >= kReadFailureLogInterval)
                    {
                        PLATFORM_LOGW(kImuMonitorLogTag,
                                      "MAG sample unavailable (ret=%d overflow=%u drdy=%u); "
                                      "backing off %d ms.",
                                      read_ret,
                                      static_cast<unsigned>(sample.overflow),
                                      static_cast<unsigned>(sample.drdy),
                                      static_cast<int>(kMagReadFailureBackoff.count()));
                        read_failure_logged = true;
                        last_read_failure_log = now;
                    }
                    std::this_thread::sleep_for(kMagReadFailureBackoff);
                }
            }
        }

    private:
        bool configureNextThread(const char *thread_name, size_t stack_size)
        {
            esp_pthread_cfg_t pthread_cfg = esp_pthread_get_default_config();
            pthread_cfg.stack_size = stack_size;
            pthread_cfg.thread_name = thread_name;
            pthread_cfg.inherit_cfg = false;
            if (esp_pthread_set_cfg(&pthread_cfg) != ESP_OK)
            {
                PLATFORM_LOGE(kImuMonitorLogTag,
                              "Failed to configure pthread %s (stack=%u).",
                              thread_name,
                              static_cast<unsigned>(stack_size));
                return false;
            }
            return true;
        }

        std::thread worker_thread_;
        std::thread mag_worker_thread_;
        std::atomic_bool stop_flag_;
        std::atomic_bool running_;

        mutable std::mutex latest_data_mutex_;
        std::optional<ImuData> latest_data_;

        std::unique_ptr<Publisher<ImuData>> data_publisher_;

        std::mutex ekf_mutex_;
        Ekf::AttitudeEkf ekf_;
        bool magnetometer_ready_;
        std::array<int16_t, 3> last_magnetic_raw_;
        std::array<float, 3> last_magnetic_ut_;
        bool last_magnetic_valid_;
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
