#include "hmi/hmi_monitor.h"

#include <memory>

#include "navigation/navigation_state_service.h"
#include "ride/odo_trip_service.h"

#include "lvgl_proxy.hpp"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kHmiMonitorLogTag[] = "hmi_monitor";
}

namespace Hmi
{
class HmiMonitor::Impl
{
    public:
        Impl()
            : ui_proxy_(std::make_unique<LvglProxy>())
            , navigation_subscription_id_(Navigation::NavigationStateService::kInvalidSubscriptionId)
            , ride_subscription_id_(Ride::OdoTripService::kInvalidSubscriptionId)
        {
            if (!ui_proxy_ || !ui_proxy_->start())
            {
                PLATFORM_LOGE(kHmiMonitorLogTag, "Failed to start LVGL proxy.");
            }

            navigation_subscription_id_ = Navigation::NavigationStateService::instance().subscribe(
                [this](const Navigation::NavigationState &data) {
                    if (ui_proxy_)
                    {
                        ui_proxy_->onNavigationState(data);
                    }
                });

            ride_subscription_id_ = Ride::OdoTripService::instance().subscribe(
                [this](const Ride::RideMetrics &data) {
                    if (ui_proxy_)
                    {
                        ui_proxy_->onRideMetrics(data);
                    }
                });
        }

        ~Impl()
        {
            if (navigation_subscription_id_ != Navigation::NavigationStateService::kInvalidSubscriptionId)
            {
                (void)Navigation::NavigationStateService::instance().unsubscribe(navigation_subscription_id_);
            }

            if (ride_subscription_id_ != Ride::OdoTripService::kInvalidSubscriptionId)
            {
                (void)Ride::OdoTripService::instance().unsubscribe(ride_subscription_id_);
            }

            if (ui_proxy_)
            {
                ui_proxy_->stop();
            }
        }

        bool isRunning() const
        {
            return ui_proxy_ && ui_proxy_->isRunning();
        }

    private:
        std::unique_ptr<LvglProxy> ui_proxy_;
        Navigation::NavigationStateService::SubscriptionId navigation_subscription_id_;
        Ride::OdoTripService::SubscriptionId ride_subscription_id_;
};

HmiMonitor::HmiMonitor()
    : impl_(std::make_unique<Impl>())
{
}

HmiMonitor::~HmiMonitor() = default;

HmiMonitor& HmiMonitor::instance()
{
    static HmiMonitor monitor;
    return monitor;
}

bool HmiMonitor::isRunning() const
{
    return impl_ ? impl_->isRunning() : false;
}
}  // namespace Hmi
