#include "navigation/navigation_state_service.h"

#include <cmath>
#include <memory>
#include <mutex>
#include <utility>

#include "attitude/imu_monitor.h"
#include "data_publisher/data_publisher.hpp"
#include "gnss_data_parser.h"
#include "location/gnss_monitor.h"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kNavigationLogTag[] = "nav_state";
constexpr int kUtcOffsetHours = 8;
constexpr float kMovingSpeedThresholdKph = 1.5f;

float normalizeAngleDeg(const float angle_deg)
{
    float normalized = std::fmod(angle_deg, 360.0f);
    if (normalized < 0.0f)
    {
        normalized += 360.0f;
    }

    return normalized;
}

bool convertUtcToUtc8(const uint8_t utc_hour,
                      const uint8_t utc_minute,
                      const uint8_t utc_second,
                      uint8_t *local_hour,
                      uint8_t *local_minute)
{
    int total_seconds;
    int wrapped_seconds;
    const int day_seconds = 24 * 3600;

    if (local_hour == nullptr || local_minute == nullptr)
    {
        return false;
    }

    if (utc_hour >= 24 || utc_minute >= 60 || utc_second >= 60)
    {
        return false;
    }

    total_seconds = static_cast<int>(utc_hour) * 3600
        + static_cast<int>(utc_minute) * 60
        + static_cast<int>(utc_second)
        + kUtcOffsetHours * 3600;
    wrapped_seconds = (total_seconds % day_seconds + day_seconds) % day_seconds;

    *local_hour = static_cast<uint8_t>(wrapped_seconds / 3600);
    *local_minute = static_cast<uint8_t>((wrapped_seconds % 3600) / 60);
    return true;
}

bool isPositionValid(const Location::GNSSData &data)
{
    return data.fix_type != Location::NMEA::FixType::NO_FIX
        && std::isfinite(data.latitude)
        && std::isfinite(data.longitude)
        && !(std::fabs(data.latitude) < 0.000001 && std::fabs(data.longitude) < 0.000001);
}

bool isMovingFromGnss(const Location::GNSSData &data)
{
    return std::isfinite(data.speed_kph) && data.speed_kph >= kMovingSpeedThresholdKph;
}

bool canUseGnssTrueTrackAsPublicHeading(const Location::GNSSData &data)
{
    return isPositionValid(data) && isMovingFromGnss(data) && std::isfinite(data.true_track);
}

Navigation::NavFixType convertFixType(const Location::NMEA::FixType fix_type)
{
    switch (fix_type)
    {
        case Location::NMEA::FixType::FIX_3D:
        {
            return Navigation::NavFixType::FIX_3D;
        }
        case Location::NMEA::FixType::FIX_2D:
        {
            return Navigation::NavFixType::FIX_2D;
        }
        case Location::NMEA::FixType::NO_FIX:
        {
            return Navigation::NavFixType::NO_FIX;
        }
        case Location::NMEA::FixType::UNKNOWN:
        default:
        {
            return Navigation::NavFixType::UNKNOWN;
        }
    }
}
}  // namespace

namespace Navigation
{
NavigationState::NavigationState()
    : timestamp(std::chrono::steady_clock::now())
    , position_timestamp(std::chrono::system_clock::time_point())
    , latitude(0.0)
    , longitude(0.0)
    , speed_kph(0.0f)
    , altitude_m(0.0f)
    , heading_deg(0.0f)
    , roll_deg(0.0f)
    , pitch_deg(0.0f)
    , temperature_c(0.0f)
    , pressure_pa(0.0f)
    , hdop(0.0f)
    , has_gnss(false)
    , has_imu(false)
    , position_valid(false)
    , heading_valid(false)
    , clock_valid(false)
    , hdop_valid(false)
    , pressure_valid(false)
    , moving(false)
    , local_hour(0)
    , local_minute(0)
    , fix_type(NavFixType::NO_FIX)
{
}

class NavigationStateService::Impl
{
    public:
        using DataSubscriber = NavigationStateService::DataSubscriber;
        using SubscriptionId = NavigationStateService::SubscriptionId;

        Impl()
            : mutex_()
            , latest_gnss_()
            , latest_imu_()
            , latest_state_()
            , publisher_(std::make_unique<Publisher<NavigationState>>())
            , running_(false)
            , gnss_subscription_id_(Location::GNSSMonitor::kInvalidSubscriptionId)
            , imu_subscription_id_(Attitude::ImuMonitor::kInvalidSubscriptionId)
        {
            gnss_subscription_id_ = Location::GNSSMonitor::instance().subscribe(
                [this](const Location::GNSSData &data) {
                    onGnssData(data);
                });
            imu_subscription_id_ = Attitude::ImuMonitor::instance().subscribe(
                [this](const Attitude::ImuData &data) {
                    onImuData(data);
                });

            running_ = gnss_subscription_id_ != Location::GNSSMonitor::kInvalidSubscriptionId
                && imu_subscription_id_ != Attitude::ImuMonitor::kInvalidSubscriptionId;

            if (running_)
            {
                PLATFORM_LOGI(kNavigationLogTag, "Navigation state service started.");
            }
            else
            {
                PLATFORM_LOGE(kNavigationLogTag, "Failed to start navigation state service.");
            }
        }

        ~Impl()
        {
            if (gnss_subscription_id_ != Location::GNSSMonitor::kInvalidSubscriptionId)
            {
                (void)Location::GNSSMonitor::instance().unsubscribe(gnss_subscription_id_);
            }

            if (imu_subscription_id_ != Attitude::ImuMonitor::kInvalidSubscriptionId)
            {
                (void)Attitude::ImuMonitor::instance().unsubscribe(imu_subscription_id_);
            }
        }

        SubscriptionId subscribe(DataSubscriber subscriber)
        {
            if (!publisher_)
            {
                return NavigationStateService::kInvalidSubscriptionId;
            }

            return publisher_->subscribe(std::move(subscriber));
        }

        bool unsubscribe(const SubscriptionId subscription_id)
        {
            if (!publisher_)
            {
                return false;
            }

            return publisher_->unsubscribe(subscription_id);
        }

        std::optional<NavigationState> getLatestState() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return latest_state_;
        }

        bool isRunning() const
        {
            return running_;
        }

    private:
        void onGnssData(const Location::GNSSData &data)
        {
            NavigationState state;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                latest_gnss_ = data;
                state = buildStateLocked();
                latest_state_ = state;
            }

            if (publisher_)
            {
                publisher_->publish(state);
            }
        }

        void onImuData(const Attitude::ImuData &data)
        {
            NavigationState state;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                latest_imu_ = data;
                state = buildStateLocked();
                latest_state_ = state;
            }

            if (publisher_)
            {
                publisher_->publish(state);
            }
        }

        NavigationState buildStateLocked() const
        {
            NavigationState state;

            if (latest_gnss_.has_value())
            {
                const Location::GNSSData &gnss = latest_gnss_.value();
                state.has_gnss = true;
                state.position_timestamp = gnss.timestamp;
                state.latitude = gnss.latitude;
                state.longitude = gnss.longitude;
                state.speed_kph = static_cast<float>(gnss.speed_kph);
                state.altitude_m = static_cast<float>(gnss.altitude_m);
                state.fix_type = convertFixType(gnss.fix_type);
                state.position_valid = isPositionValid(gnss);

                if (gnss.dop[1] > 0.0)
                {
                    state.hdop = static_cast<float>(gnss.dop[1]);
                    state.hdop_valid = true;
                }

                if (gnss.utc_valid
                    && convertUtcToUtc8(gnss.utc_hour,
                                        gnss.utc_minute,
                                        gnss.utc_second,
                                        &state.local_hour,
                                        &state.local_minute))
                {
                    state.clock_valid = true;
                }

                state.moving = isMovingFromGnss(gnss);

                if (canUseGnssTrueTrackAsPublicHeading(gnss))
                {
                    state.heading_deg = normalizeAngleDeg(static_cast<float>(gnss.true_track));
                    state.heading_valid = true;
                }
            }

            if (latest_imu_.has_value())
            {
                const Attitude::ImuData &imu = latest_imu_.value();
                state.has_imu = true;
                state.roll_deg = imu.roll_deg;
                state.pitch_deg = imu.pitch_deg;
                state.temperature_c = imu.temperature_c;
                state.pressure_pa = imu.pressure_pa;
                state.pressure_valid = imu.pressure_valid;

                // During the indoor-first checkpoint, IMU yaw and the current
                // magnetic/learner seam remain observability-only. Public
                // heading stays true-north-or-invalid and is not promoted from
                // attitude-local fields here.
            }

            return state;
        }

    private:
        mutable std::mutex mutex_;
        std::optional<Location::GNSSData> latest_gnss_;
        std::optional<Attitude::ImuData> latest_imu_;
        std::optional<NavigationState> latest_state_;
        std::unique_ptr<Publisher<NavigationState>> publisher_;
        bool running_;
        Location::GNSSMonitor::SubscriptionId gnss_subscription_id_;
        Attitude::ImuMonitor::SubscriptionId imu_subscription_id_;
};

NavigationStateService::NavigationStateService()
    : impl_(std::make_unique<Impl>())
{
}

NavigationStateService::~NavigationStateService() = default;

NavigationStateService& NavigationStateService::instance()
{
    static NavigationStateService service;
    return service;
}

NavigationStateService::SubscriptionId NavigationStateService::subscribe(DataSubscriber subscriber)
{
    return impl_ ? impl_->subscribe(std::move(subscriber)) : kInvalidSubscriptionId;
}

bool NavigationStateService::unsubscribe(const SubscriptionId subscription_id)
{
    return impl_ ? impl_->unsubscribe(subscription_id) : false;
}

std::optional<NavigationState> NavigationStateService::getLatestState() const
{
    return impl_ ? impl_->getLatestState() : std::nullopt;
}

bool NavigationStateService::isRunning() const
{
    return impl_ ? impl_->isRunning() : false;
}
}  // namespace Navigation
