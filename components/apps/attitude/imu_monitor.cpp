#include "attitude/imu_monitor.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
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
constexpr float kDegToRad = 0.0174532925f;
constexpr float kGnssHeadingMinSpeedKph = 2.0f;
constexpr float kYawGainMin = 0.04f;
constexpr float kYawGainMax = 0.35f;
constexpr float kYawGainMaxSpeedKph = 28.0f;
constexpr auto kSampleInterval = std::chrono::milliseconds(10);
constexpr auto kReadFailureBackoff = std::chrono::milliseconds(20);
constexpr uint16_t kMagneticHealthyWindowSamples = 25;
constexpr uint16_t kMagneticCalibrationMinSamples = 100;
constexpr int16_t kMagneticCalibrationMinSpanCounts = 20;
constexpr float kMagneticCandidateMinNormCounts = 10.0f;
constexpr uint16_t kMagneticTrueOffsetMinSamples = 50;
constexpr float kMagneticTrueOffsetMaxErrorDeg = 15.0f;
constexpr auto kMagneticTrueReferenceMaxAge = std::chrono::seconds(2);

struct MagneticTrueReferenceSample
{
    std::chrono::system_clock::time_point timestamp{};
    float heading_deg = 0.0f;
    float speed_kph = 0.0f;
    uint32_t age_ms = 0;
    bool valid = false;
    bool healthy = false;
    bool fresh = false;
    bool bench = false;
};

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
            , gnss_timestamp_()
            , gnss_fix_type_(Location::NMEA::FixType::NO_FIX)
            , magnetic_healthy_streak_(0)
            , magnetic_calibration_initialized_(false)
            , magnetic_calibration_samples_(0)
            , magnetic_min_x_(0)
            , magnetic_max_x_(0)
            , magnetic_min_y_(0)
            , magnetic_max_y_(0)
            , magnetic_true_offset_sin_sum_(0.0f)
            , magnetic_true_offset_cos_sum_(0.0f)
            , magnetic_true_offset_samples_(0)
            , magnetic_true_offset_error_deg_(0.0f)
            , magnetic_true_last_reference_timestamp_()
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
                std::copy_n(raw_sample.mag_raw, 3, data.magnetic_raw.begin());
                data.magnetic_reachable = (raw_sample.mag_reachable != 0);
                data.magnetic_valid = (raw_sample.mag_valid != 0);
                data.magnetic_overflow = (raw_sample.mag_overflow != 0);
                data.magnetic_status_code = raw_sample.mag_status_code;
                updateMagneticGate(data.magnetic_reachable,
                                   data.magnetic_valid,
                                   data.magnetic_overflow,
                                   data.magnetic_status_code,
                                   &data);
                updateMagneticCalibration(data.magnetic_gate_state,
                                          data.magnetic_raw,
                                          &data);
                updateMagneticCandidate(data.magnetic_gate_state,
                                        data.magnetic_calibration_ready,
                                        data.magnetic_raw,
                                        data.magnetic_calibration_bias,
                                        &data);
                updateMagneticTrueOffsetLearning(data.magnetic_gate_state,
                                                 data.magnetic_calibration_ready,
                                                 data.magnetic_candidate_valid,
                                                 data.magnetic_candidate_deg,
                                                 &data);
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

        void updateMagneticGate(const bool magnetic_reachable,
                                const bool magnetic_valid,
                                const bool magnetic_overflow,
                                const int magnetic_status_code,
                                ImuData *data)
        {
            if (data == nullptr)
            {
                return;
            }

            const bool healthy_sample = magnetic_reachable
                && magnetic_valid
                && !magnetic_overflow
                && magnetic_status_code == 0;

            if (healthy_sample)
            {
                if (magnetic_healthy_streak_ < kMagneticHealthyWindowSamples)
                {
                    ++magnetic_healthy_streak_;
                }
            }
            else
            {
                magnetic_healthy_streak_ = 0;
            }

            data->magnetic_healthy_streak = magnetic_healthy_streak_;

            if (!magnetic_reachable || magnetic_status_code != 0)
            {
                data->magnetic_gate_state = MagneticGateState::BLOCKED;
                return;
            }

            if (magnetic_healthy_streak_ >= kMagneticHealthyWindowSamples)
            {
                data->magnetic_gate_state = MagneticGateState::READY;
                return;
            }

            data->magnetic_gate_state = MagneticGateState::UNSTABLE;
        }

        void resetMagneticCalibration(ImuData *data)
        {
            magnetic_calibration_initialized_ = false;
            magnetic_calibration_samples_ = 0;
            magnetic_min_x_ = 0;
            magnetic_max_x_ = 0;
            magnetic_min_y_ = 0;
            magnetic_max_y_ = 0;

            if (data != nullptr)
            {
                data->magnetic_calibration_bias = {0.0f, 0.0f};
                data->magnetic_calibration_ready = false;
                data->magnetic_calibration_samples = 0;
            }
        }

        void updateMagneticCalibration(const MagneticGateState gate_state,
                                       const std::array<int16_t, 3> &magnetic_raw,
                                       ImuData *data)
        {
            if (data == nullptr)
            {
                return;
            }

            if (gate_state != MagneticGateState::READY)
            {
                resetMagneticCalibration(data);
                return;
            }

            const int16_t magnetic_x = magnetic_raw[0];
            const int16_t magnetic_y = magnetic_raw[1];

            if (!magnetic_calibration_initialized_)
            {
                magnetic_min_x_ = magnetic_x;
                magnetic_max_x_ = magnetic_x;
                magnetic_min_y_ = magnetic_y;
                magnetic_max_y_ = magnetic_y;
                magnetic_calibration_initialized_ = true;
            }
            else
            {
                magnetic_min_x_ = std::min(magnetic_min_x_, magnetic_x);
                magnetic_max_x_ = std::max(magnetic_max_x_, magnetic_x);
                magnetic_min_y_ = std::min(magnetic_min_y_, magnetic_y);
                magnetic_max_y_ = std::max(magnetic_max_y_, magnetic_y);
            }

            if (magnetic_calibration_samples_ < std::numeric_limits<uint16_t>::max())
            {
                ++magnetic_calibration_samples_;
            }

            const int16_t span_x = static_cast<int16_t>(magnetic_max_x_ - magnetic_min_x_);
            const int16_t span_y = static_cast<int16_t>(magnetic_max_y_ - magnetic_min_y_);

            data->magnetic_calibration_samples = magnetic_calibration_samples_;
            data->magnetic_calibration_bias = {
                0.5f * static_cast<float>(magnetic_min_x_ + magnetic_max_x_),
                0.5f * static_cast<float>(magnetic_min_y_ + magnetic_max_y_)};
            data->magnetic_calibration_ready = magnetic_calibration_samples_ >= kMagneticCalibrationMinSamples
                && span_x >= kMagneticCalibrationMinSpanCounts
                && span_y >= kMagneticCalibrationMinSpanCounts;
        }

        void updateMagneticCandidate(const MagneticGateState gate_state,
                                     const bool calibration_ready,
                                     const std::array<int16_t, 3> &magnetic_raw,
                                     const std::array<float, 2> &magnetic_calibration_bias,
                                     ImuData *data)
        {
            if (data == nullptr)
            {
                return;
            }

            data->magnetic_candidate_deg = 0.0f;
            data->magnetic_candidate_valid = false;

            if (gate_state != MagneticGateState::READY || !calibration_ready)
            {
                return;
            }

            const float corrected_x = static_cast<float>(magnetic_raw[0])
                - magnetic_calibration_bias[0];
            const float corrected_y = static_cast<float>(magnetic_raw[1])
                - magnetic_calibration_bias[1];
            const float norm_sq = corrected_x * corrected_x + corrected_y * corrected_y;

            if (norm_sq < (kMagneticCandidateMinNormCounts * kMagneticCandidateMinNormCounts))
            {
                return;
            }

            data->magnetic_candidate_deg = normalizeAngleDeg(
                std::atan2(corrected_y, corrected_x) * kRadToDeg);
            data->magnetic_candidate_valid = true;
        }

        void resetMagneticTrueOffsetLearning(ImuData *data)
        {
            magnetic_true_offset_sin_sum_ = 0.0f;
            magnetic_true_offset_cos_sum_ = 0.0f;
            magnetic_true_offset_samples_ = 0;
            magnetic_true_offset_error_deg_ = 0.0f;

            if (data != nullptr)
            {
                data->magnetic_true_offset_deg = 0.0f;
                data->magnetic_true_offset_valid = false;
                data->magnetic_true_offset_samples = 0;
                data->magnetic_true_offset_error_deg = 0.0f;
                data->magnetic_true_candidate_deg = 0.0f;
                data->magnetic_true_candidate_valid = false;
            }
        }

        void seedMagneticTrueOffsetLearning(const float observed_offset_deg)
        {
            const float observed_offset_rad = observed_offset_deg * kDegToRad;
            magnetic_true_offset_sin_sum_ = std::sin(observed_offset_rad);
            magnetic_true_offset_cos_sum_ = std::cos(observed_offset_rad);
            magnetic_true_offset_samples_ = 1;
            magnetic_true_offset_error_deg_ = 0.0f;
        }

        MagneticTrueReferenceSample getRealMagneticTrueReferenceSample()
        {
            MagneticTrueReferenceSample sample;

            bool has_gnss_heading = false;
            float gnss_heading_deg = 0.0f;
            float gnss_speed_kph = 0.0f;
            std::chrono::system_clock::time_point gnss_timestamp;
            Location::NMEA::FixType gnss_fix_type = Location::NMEA::FixType::NO_FIX;
            {
                std::lock_guard<std::mutex> lock(gnss_state_mutex_);
                has_gnss_heading = has_gnss_heading_;
                gnss_heading_deg = gnss_heading_deg_;
                gnss_speed_kph = gnss_speed_kph_;
                gnss_timestamp = gnss_timestamp_;
                gnss_fix_type = gnss_fix_type_;
            }

            sample.timestamp = gnss_timestamp;
            sample.heading_deg = gnss_heading_deg;
            sample.speed_kph = gnss_speed_kph;
            sample.healthy = has_gnss_heading
                && gnss_fix_type != Location::NMEA::FixType::NO_FIX;
            if (gnss_timestamp.time_since_epoch().count() > 0)
            {
                const auto now = std::chrono::system_clock::now();
                const auto age = now >= gnss_timestamp
                    ? (now - gnss_timestamp)
                    : std::chrono::system_clock::duration::zero();
                sample.age_ms = static_cast<uint32_t>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(age).count());
                sample.fresh = age <= kMagneticTrueReferenceMaxAge;
            }

            sample.valid = sample.healthy
                && sample.fresh
                && sample.speed_kph >= kGnssHeadingMinSpeedKph;
            return sample;
        }

        bool isNewMagneticTrueReferenceWindow(const MagneticTrueReferenceSample &reference) const
        {
            return reference.timestamp.time_since_epoch().count() > 0
                && reference.timestamp != magnetic_true_last_reference_timestamp_;
        }

        void consumeMagneticTrueReferenceWindow(const MagneticTrueReferenceSample &reference,
                                                const float magnetic_candidate_deg)
        {
            const float observed_offset_deg = normalizeAngleDeg(
                reference.heading_deg - magnetic_candidate_deg);

            if (magnetic_true_offset_samples_ == 0)
            {
                seedMagneticTrueOffsetLearning(observed_offset_deg);
            }
            else
            {
                const float observed_offset_rad = observed_offset_deg * kDegToRad;
                const float next_sin_sum = magnetic_true_offset_sin_sum_ + std::sin(observed_offset_rad);
                const float next_cos_sum = magnetic_true_offset_cos_sum_ + std::cos(observed_offset_rad);
                const float next_offset_deg = normalizeAngleDeg(
                    std::atan2(next_sin_sum, next_cos_sum) * kRadToDeg);
                const float next_error_deg = std::fabs(
                    shortestAngleDiffDeg(observed_offset_deg, next_offset_deg));

                if (next_error_deg > kMagneticTrueOffsetMaxErrorDeg)
                {
                    seedMagneticTrueOffsetLearning(observed_offset_deg);
                }
                else
                {
                    magnetic_true_offset_sin_sum_ = next_sin_sum;
                    magnetic_true_offset_cos_sum_ = next_cos_sum;
                    if (magnetic_true_offset_samples_ < std::numeric_limits<uint16_t>::max())
                    {
                        ++magnetic_true_offset_samples_;
                    }
                    magnetic_true_offset_error_deg_ = next_error_deg;
                }
            }

            magnetic_true_last_reference_timestamp_ = reference.timestamp;
        }

        void populateMagneticTrueOffsetLearning(const float magnetic_candidate_deg,
                                                ImuData *data) const
        {
            if (data == nullptr || magnetic_true_offset_samples_ == 0)
            {
                return;
            }

            const float learned_offset_deg = normalizeAngleDeg(
                std::atan2(magnetic_true_offset_sin_sum_, magnetic_true_offset_cos_sum_) * kRadToDeg);
            data->magnetic_true_offset_deg = learned_offset_deg;
            data->magnetic_true_offset_valid =
                magnetic_true_offset_samples_ >= kMagneticTrueOffsetMinSamples;
            data->magnetic_true_offset_samples = magnetic_true_offset_samples_;
            data->magnetic_true_offset_error_deg = magnetic_true_offset_error_deg_;
            data->magnetic_true_candidate_deg = normalizeAngleDeg(
                magnetic_candidate_deg + learned_offset_deg);
            data->magnetic_true_candidate_valid = data->magnetic_true_offset_valid;
        }

        void updateMagneticTrueOffsetLearning(const MagneticGateState gate_state,
                                              const bool calibration_ready,
                                              const bool magnetic_candidate_valid,
                                              const float magnetic_candidate_deg,
                                              ImuData *data)
        {
            if (data == nullptr)
            {
                return;
            }

            MagneticTrueReferenceSample reference = getRealMagneticTrueReferenceSample();

            const bool learning_inputs_ready = gate_state == MagneticGateState::READY
                && calibration_ready
                && magnetic_candidate_valid;

            data->magnetic_true_reference_valid = reference.valid;
            data->magnetic_true_reference_healthy = reference.healthy;
            data->magnetic_true_reference_fresh = reference.fresh;
            data->magnetic_true_reference_age_ms = reference.age_ms;
            data->magnetic_true_reference_speed_kph = reference.speed_kph;
            data->magnetic_true_reference_bench = reference.bench;

            if (!learning_inputs_ready || !reference.valid)
            {
                resetMagneticTrueOffsetLearning(data);
                return;
            }

            // Advance only once per fresh real-GNSS window; repeated 10 ms IMU
            // ticks against the same reference just republish the current learner state.
            if (isNewMagneticTrueReferenceWindow(reference))
            {
                consumeMagneticTrueReferenceWindow(reference, magnetic_candidate_deg);
            }

            populateMagneticTrueOffsetLearning(magnetic_candidate_deg, data);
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
            gnss_timestamp_ = data.timestamp;
            gnss_fix_type_ = data.fix_type;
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
        std::chrono::system_clock::time_point gnss_timestamp_;
        Location::NMEA::FixType gnss_fix_type_;
        uint16_t magnetic_healthy_streak_;
        bool magnetic_calibration_initialized_;
        uint16_t magnetic_calibration_samples_;
        int16_t magnetic_min_x_;
        int16_t magnetic_max_x_;
        int16_t magnetic_min_y_;
        int16_t magnetic_max_y_;
        float magnetic_true_offset_sin_sum_;
        float magnetic_true_offset_cos_sum_;
        uint16_t magnetic_true_offset_samples_;
        float magnetic_true_offset_error_deg_;
        // Preserve the last consumed real-GNSS window across learner resets so
        // the same stale window cannot be recounted after qualification returns.
        std::chrono::system_clock::time_point magnetic_true_last_reference_timestamp_;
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
