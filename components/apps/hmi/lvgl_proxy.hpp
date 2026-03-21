#pragma once

#include "navigation/navigation_state_service.h"
#include "ride/odo_trip_service.h"

namespace Hmi
{
class LvglProxy
{
    public:
        LvglProxy();
        ~LvglProxy();

        LvglProxy(const LvglProxy &) = delete;
        LvglProxy &operator=(const LvglProxy &) = delete;
        LvglProxy(LvglProxy &&) = delete;
        LvglProxy &operator=(LvglProxy &&) = delete;

        bool start();
        void stop();
        bool isRunning() const;

        void onNavigationState(const Navigation::NavigationState &state);
        void onRideMetrics(const Ride::RideMetrics &metrics);

    private:
        class Impl;
        Impl *impl_;
};
}  // namespace Hmi
