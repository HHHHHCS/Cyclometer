#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace Navigation
{
enum class NavFixType : uint8_t
{
    NO_FIX = 0,
    FIX_2D,
    FIX_3D,
    UNKNOWN,
};

struct NavigationState
{
    std::chrono::steady_clock::time_point timestamp;
    std::chrono::system_clock::time_point position_timestamp;
    double latitude;
    double longitude;
    float speed_kph;
    float altitude_m;
    float heading_deg;
    float roll_deg;
    float pitch_deg;
    float temperature_c;
    float pressure_pa;
    float hdop;
    bool has_gnss;
    bool has_imu;
    bool position_valid;
    bool heading_valid;
    bool clock_valid;
    bool hdop_valid;
    bool pressure_valid;
    bool moving;
    uint8_t local_hour;
    uint8_t local_minute;
    NavFixType fix_type;

    NavigationState();
};

class NavigationStateService
{
    public:
        using DataSubscriber = std::function<void(const NavigationState&)>;
        using SubscriptionId = uint64_t;

        static constexpr SubscriptionId kInvalidSubscriptionId = 0;

        NavigationStateService();
        ~NavigationStateService();

        NavigationStateService(const NavigationStateService &) = delete;
        NavigationStateService &operator=(const NavigationStateService &) = delete;
        NavigationStateService(NavigationStateService &&) = delete;
        NavigationStateService &operator=(NavigationStateService &&) = delete;

        static NavigationStateService& instance();

        SubscriptionId subscribe(DataSubscriber subscriber);
        bool unsubscribe(SubscriptionId subscription_id);
        std::optional<NavigationState> getLatestState() const;
        bool isRunning() const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Navigation
