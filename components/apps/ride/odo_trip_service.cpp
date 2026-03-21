#include "ride/odo_trip_service.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

#include "navigation/navigation_state_service.h"
#include "storage.h"

#include "data_publisher/data_publisher.hpp"
#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kRideLogTag[] = "odo_trip";
constexpr char kRideNamespace[] = "ride";
constexpr char kOdoKey[] = "odo_mm";
constexpr char kTripKey[] = "trip_mm";
constexpr float kPi = 3.14159265358979323846f;
constexpr double kEarthRadiusM = 6371000.0;
constexpr double kMinDistanceM = 1.2;
constexpr float kMaxHdop = 4.5f;
constexpr float kMovingSpeedThresholdKph = 1.5f;
constexpr auto kPersistInterval = std::chrono::seconds(60);
constexpr double kPersistDistanceM = 120.0;

double degToRad(const double deg)
{
    return deg * (double)kPi / 180.0;
}

double computeDistanceMeters(const double latitude_a,
                             const double longitude_a,
                             const double latitude_b,
                             const double longitude_b)
{
    const double delta_lat = degToRad(latitude_b - latitude_a);
    const double delta_lon = degToRad(longitude_b - longitude_a);
    const double lat_a_rad = degToRad(latitude_a);
    const double lat_b_rad = degToRad(latitude_b);
    const double sin_lat = std::sin(delta_lat / 2.0);
    const double sin_lon = std::sin(delta_lon / 2.0);
    const double a = sin_lat * sin_lat
        + std::cos(lat_a_rad) * std::cos(lat_b_rad) * sin_lon * sin_lon;
    const double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
    return kEarthRadiusM * c;
}

uint64_t metersToMillimeters(const double meters)
{
    if (meters <= 0.0)
    {
        return 0;
    }

    return static_cast<uint64_t>(std::llround(meters * 1000.0));
}

double millimetersToMeters(const uint64_t millimeters)
{
    return static_cast<double>(millimeters) / 1000.0;
}
}  // namespace

namespace Ride
{
RideMetrics::RideMetrics()
    : timestamp(std::chrono::steady_clock::now())
    , odometer_km(0.0)
    , trip_km(0.0)
    , moving_time_seconds(0)
    , moving(false)
    , persistence_ready(false)
{
}

class OdoTripService::Impl
{
    public:
        using DataSubscriber = OdoTripService::DataSubscriber;
        using SubscriptionId = OdoTripService::SubscriptionId;

        Impl()
            : mutex_()
            , latest_metrics_()
            , publisher_(std::make_unique<Publisher<RideMetrics>>())
            , running_(false)
            , persistence_ready_(false)
            , odometer_m_(0.0)
            , trip_m_(0.0)
            , moving_time_seconds_(0)
            , last_saved_odometer_m_(0.0)
            , last_saved_trip_m_(0.0)
            , last_persist_tp_(std::chrono::steady_clock::now())
            , last_position_timestamp_()
            , last_latitude_(0.0)
            , last_longitude_(0.0)
            , has_last_position_(false)
            , moving_time_anchor_()
            , was_moving_(false)
            , navigation_subscription_id_(Navigation::NavigationStateService::kInvalidSubscriptionId)
        {
            loadPersistedMetrics();

            navigation_subscription_id_ = Navigation::NavigationStateService::instance().subscribe(
                [this](const Navigation::NavigationState &state) {
                    onNavigationState(state);
                });

            running_ = navigation_subscription_id_ != Navigation::NavigationStateService::kInvalidSubscriptionId;
            if (running_)
            {
                PLATFORM_LOGI(kRideLogTag, "ODO/TRIP service started.");
            }
            else
            {
                PLATFORM_LOGE(kRideLogTag, "Failed to start ODO/TRIP service.");
            }
        }

        ~Impl()
        {
            persistMetrics();

            if (navigation_subscription_id_ != Navigation::NavigationStateService::kInvalidSubscriptionId)
            {
                (void)Navigation::NavigationStateService::instance().unsubscribe(navigation_subscription_id_);
            }
        }

        SubscriptionId subscribe(DataSubscriber subscriber)
        {
            if (!publisher_)
            {
                return OdoTripService::kInvalidSubscriptionId;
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

        std::optional<RideMetrics> getLatestMetrics() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return latest_metrics_;
        }

        bool isRunning() const
        {
            return running_;
        }

        void resetTrip()
        {
            RideMetrics metrics;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                trip_m_ = 0.0;
                moving_time_seconds_ = 0;
                last_saved_trip_m_ = 0.0;
                moving_time_anchor_ = std::chrono::steady_clock::time_point();
                was_moving_ = false;
                metrics = buildMetricsLocked(false);
                latest_metrics_ = metrics;
            }

            persistMetrics();
            publish(metrics);
        }

    private:
        void loadPersistedMetrics()
        {
            uint64_t odometer_mm = 0;
            uint64_t trip_mm = 0;

            if (storage_dev_nvs_get_u64(STORAGE_DEV_0, kRideNamespace, kOdoKey, &odometer_mm) == 0)
            {
                odometer_m_ = millimetersToMeters(odometer_mm);
                last_saved_odometer_m_ = odometer_m_;
                persistence_ready_ = true;
            }

            if (storage_dev_nvs_get_u64(STORAGE_DEV_0, kRideNamespace, kTripKey, &trip_mm) == 0)
            {
                trip_m_ = millimetersToMeters(trip_mm);
                last_saved_trip_m_ = trip_m_;
                persistence_ready_ = true;
            }
        }

        void onNavigationState(const Navigation::NavigationState &state)
        {
            RideMetrics metrics;
            bool should_publish = false;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                should_publish = processNavigationLocked(state);
                metrics = buildMetricsLocked(state.moving);
                latest_metrics_ = metrics;
            }

            maybePersist();

            if (should_publish)
            {
                publish(metrics);
            }
        }

        bool processNavigationLocked(const Navigation::NavigationState &state)
        {
            if (state.moving)
            {
                if (!was_moving_)
                {
                    moving_time_anchor_ = std::chrono::steady_clock::now();
                    was_moving_ = true;
                }
            }
            else if (was_moving_)
            {
                const auto moving_duration = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - moving_time_anchor_);
                moving_time_seconds_ += static_cast<uint32_t>(std::max<int64_t>(0, moving_duration.count()));
                moving_time_anchor_ = std::chrono::steady_clock::time_point();
                was_moving_ = false;
            }

            if (!state.position_valid)
            {
                return true;
            }

            if (state.hdop_valid && state.hdop > kMaxHdop)
            {
                return true;
            }

            if (last_position_timestamp_.has_value()
                && state.position_timestamp <= last_position_timestamp_.value())
            {
                return true;
            }

            if (!has_last_position_)
            {
                last_position_timestamp_ = state.position_timestamp;
                last_latitude_ = state.latitude;
                last_longitude_ = state.longitude;
                has_last_position_ = true;
                return true;
            }

            const double distance_m = computeDistanceMeters(last_latitude_,
                                                           last_longitude_,
                                                           state.latitude,
                                                           state.longitude);
            const auto delta_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                state.position_timestamp - last_position_timestamp_.value());
            const double delta_sec = delta_ms.count() > 0 ? static_cast<double>(delta_ms.count()) / 1000.0 : 0.0;
            const double max_reasonable_distance =
                std::max(80.0, delta_sec > 0.0 ? delta_sec * 25.0 : 80.0);

            last_position_timestamp_ = state.position_timestamp;
            last_latitude_ = state.latitude;
            last_longitude_ = state.longitude;

            if (distance_m < kMinDistanceM)
            {
                return true;
            }

            if (distance_m > max_reasonable_distance)
            {
                PLATFORM_LOGW(kRideLogTag,
                              "Reject GNSS jump dist=%.2fm dt=%.2fs.",
                              distance_m,
                              delta_sec);
                return true;
            }

            odometer_m_ += distance_m;
            trip_m_ += distance_m;
            return true;
        }

        RideMetrics buildMetricsLocked(const bool moving_now) const
        {
            RideMetrics metrics;
            uint32_t moving_seconds = moving_time_seconds_;

            if (moving_now && was_moving_)
            {
                const auto moving_duration = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - moving_time_anchor_);
                moving_seconds += static_cast<uint32_t>(std::max<int64_t>(0, moving_duration.count()));
            }

            metrics.odometer_km = odometer_m_ / 1000.0;
            metrics.trip_km = trip_m_ / 1000.0;
            metrics.moving_time_seconds = moving_seconds;
            metrics.moving = moving_now;
            metrics.persistence_ready = persistence_ready_;
            return metrics;
        }

        void maybePersist()
        {
            bool time_due;
            bool distance_due;
            const auto now_tp = std::chrono::steady_clock::now();

            {
                std::lock_guard<std::mutex> lock(mutex_);
                time_due = now_tp - last_persist_tp_ >= kPersistInterval;
                distance_due = std::fabs(odometer_m_ - last_saved_odometer_m_) >= kPersistDistanceM
                    || std::fabs(trip_m_ - last_saved_trip_m_) >= kPersistDistanceM;
            }

            if (!time_due && !distance_due)
            {
                return;
            }

            persistMetrics();
        }

        void persistMetrics()
        {
            double odometer_m;
            double trip_m;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                odometer_m = odometer_m_;
                trip_m = trip_m_;
            }

            if (storage_dev_nvs_set_u64(STORAGE_DEV_0,
                                        kRideNamespace,
                                        kOdoKey,
                                        metersToMillimeters(odometer_m))
                == 0
                && storage_dev_nvs_set_u64(STORAGE_DEV_0,
                                           kRideNamespace,
                                           kTripKey,
                                           metersToMillimeters(trip_m))
                    == 0)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                last_saved_odometer_m_ = odometer_m;
                last_saved_trip_m_ = trip_m;
                last_persist_tp_ = std::chrono::steady_clock::now();
                persistence_ready_ = true;
            }
        }

        void publish(const RideMetrics &metrics)
        {
            if (publisher_)
            {
                publisher_->publish(metrics);
            }
        }

    private:
        mutable std::mutex mutex_;
        std::optional<RideMetrics> latest_metrics_;
        std::unique_ptr<Publisher<RideMetrics>> publisher_;
        bool running_;
        bool persistence_ready_;
        double odometer_m_;
        double trip_m_;
        uint32_t moving_time_seconds_;
        double last_saved_odometer_m_;
        double last_saved_trip_m_;
        std::chrono::steady_clock::time_point last_persist_tp_;
        std::optional<std::chrono::system_clock::time_point> last_position_timestamp_;
        double last_latitude_;
        double last_longitude_;
        bool has_last_position_;
        std::chrono::steady_clock::time_point moving_time_anchor_;
        bool was_moving_;
        Navigation::NavigationStateService::SubscriptionId navigation_subscription_id_;
};

OdoTripService::OdoTripService()
    : impl_(std::make_unique<Impl>())
{
}

OdoTripService::~OdoTripService() = default;

OdoTripService& OdoTripService::instance()
{
    static OdoTripService service;
    return service;
}

OdoTripService::SubscriptionId OdoTripService::subscribe(DataSubscriber subscriber)
{
    return impl_ ? impl_->subscribe(std::move(subscriber)) : kInvalidSubscriptionId;
}

bool OdoTripService::unsubscribe(const SubscriptionId subscription_id)
{
    return impl_ ? impl_->unsubscribe(subscription_id) : false;
}

std::optional<RideMetrics> OdoTripService::getLatestMetrics() const
{
    return impl_ ? impl_->getLatestMetrics() : std::nullopt;
}

bool OdoTripService::isRunning() const
{
    return impl_ ? impl_->isRunning() : false;
}

void OdoTripService::resetTrip()
{
    if (impl_)
    {
        impl_->resetTrip();
    }
}
}  // namespace Ride
