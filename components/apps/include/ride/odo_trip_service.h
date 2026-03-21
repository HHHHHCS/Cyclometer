#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace Ride
{
struct RideMetrics
{
    std::chrono::steady_clock::time_point timestamp;
    double odometer_km;
    double trip_km;
    uint32_t moving_time_seconds;
    bool moving;
    bool persistence_ready;

    RideMetrics();
};

class OdoTripService
{
    public:
        using DataSubscriber = std::function<void(const RideMetrics&)>;
        using SubscriptionId = uint64_t;

        static constexpr SubscriptionId kInvalidSubscriptionId = 0;

        OdoTripService();
        ~OdoTripService();

        OdoTripService(const OdoTripService &) = delete;
        OdoTripService &operator=(const OdoTripService &) = delete;
        OdoTripService(OdoTripService &&) = delete;
        OdoTripService &operator=(OdoTripService &&) = delete;

        static OdoTripService& instance();

        SubscriptionId subscribe(DataSubscriber subscriber);
        bool unsubscribe(SubscriptionId subscription_id);
        std::optional<RideMetrics> getLatestMetrics() const;
        bool isRunning() const;
        void resetTrip();

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Ride
