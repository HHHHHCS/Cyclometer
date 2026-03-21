#pragma once

#include <cstdint>
#include <functional>
#include <memory>

namespace Location
{
struct GNSSData;

class GNSSMonitor
{
    public:
        using DataSubscriber = std::function<void(const GNSSData&)>;
        using SubscriptionId = uint64_t;

        static constexpr SubscriptionId kInvalidSubscriptionId = 0;

        GNSSMonitor();
        ~GNSSMonitor();

        GNSSMonitor(const GNSSMonitor &) = delete;
        GNSSMonitor &operator=(const GNSSMonitor &) = delete;
        GNSSMonitor(GNSSMonitor &&) = delete;
        GNSSMonitor &operator=(GNSSMonitor &&) = delete;

        static GNSSMonitor& instance();

        SubscriptionId subscribe(DataSubscriber subscriber);
        bool unsubscribe(SubscriptionId subscription_id);
        bool isReady() const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Location
