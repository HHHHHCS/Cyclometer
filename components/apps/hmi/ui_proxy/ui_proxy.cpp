#include "ui_proxy/ui_proxy.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "esp_heap_caps.h"

#include "input/input_driver.hpp"
#include "navigation/navigation_state_service.h"
#include "navigation/offline_map_service.h"
#include "ride/odo_trip_service.h"
#include "screen/screen_driver.hpp"
#include "ui/lvgl/lvgl_ui.hpp"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kUiProxyLogTag[] = "hmi_proxy";
constexpr size_t kTrackPointMaxCount = 256;
constexpr size_t kMaxInputEventsPerRun = 8;
constexpr double kTrackPointMinDistanceM = 1.5;
constexpr double kPi = 3.14159265358979323846;
constexpr double kMetersPerDegreeLatitude = 110540.0;
constexpr double kMetersPerDegreeLongitude = 111320.0;
constexpr std::array<uint8_t, 4> kBrightnessLevels = {40, 60, 80, 100};

const char *orientationName(const Hmi::Ui::OrientationMode mode)
{
    return mode == Hmi::Ui::OrientationMode::HeadingUp ? "HeadingUp" : "NorthUp";
}

const char *timerStateName(const bool paused)
{
    return paused ? "paused" : "running";
}
}  // namespace

namespace Hmi
{
namespace
{
/* 业务数据/设置/轨迹/秒表的唯一所有者。订阅回调与调度线程通过 mutex 互斥；
 * 所有跨线程数据都在锁内拷贝，屏幕刷新期间不持有该锁。 */
class UiStore
{
    public:
        UiStore()
        {
            track_points_.reserve(kTrackPointMaxCount);
            reset();
        }

        void reset()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_navigation_.reset();
            latest_ride_.reset();
            settings_ = Ui::Settings{};
            settings_.brightness_percent = 100;
            settings_.auto_dim = false;
            settings_.orientation = Ui::OrientationMode::HeadingUp;
            track_points_.clear();
            resetTimerState(std::chrono::steady_clock::now());
        }

        void onNavigationState(const Navigation::NavigationState &state)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_navigation_ = state;

            if (!state.position_valid)
            {
                return;
            }

            if (!std::isfinite(state.latitude) || !std::isfinite(state.longitude))
            {
                return;
            }

            if (std::fabs(state.latitude) < 0.000001
                && std::fabs(state.longitude) < 0.000001)
            {
                return;
            }

            if (!track_points_.empty())
            {
                const Ui::TrackPoint &last_point = track_points_.back();
                const double latitude_delta_m =
                    (state.latitude - last_point.latitude) * kMetersPerDegreeLatitude;
                const double longitude_delta_m =
                    (state.longitude - last_point.longitude)
                    * kMetersPerDegreeLongitude
                    * std::cos(state.latitude * kPi / 180.0);
                const double moved_m = std::sqrt(latitude_delta_m * latitude_delta_m
                                                 + longitude_delta_m * longitude_delta_m);
                if (moved_m < kTrackPointMinDistanceM)
                {
                    return;
                }
            }

            if (track_points_.size() >= kTrackPointMaxCount)
            {
                track_points_.erase(track_points_.begin());
            }
            track_points_.push_back(Ui::TrackPoint{state.latitude, state.longitude});
        }

        void onRideMetrics(const Ride::RideMetrics &metrics)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ride_ = metrics;
        }

        bool headingValid() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return latest_navigation_.has_value()
                && latest_navigation_->heading_valid;
        }

        Ui::Settings currentSettings() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return settings_;
        }

        std::pair<uint8_t, uint8_t> cycleBrightness()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const uint8_t before = settings_.brightness_percent;
            uint8_t after = kBrightnessLevels.front();
            for (size_t index = 0; index < kBrightnessLevels.size(); ++index)
            {
                if (kBrightnessLevels[index] == before)
                {
                    after = kBrightnessLevels[(index + 1) % kBrightnessLevels.size()];
                    break;
                }
            }
            settings_.brightness_percent = after;
            return std::make_pair(before, after);
        }

        std::pair<uint8_t, uint8_t> setBrightness(const uint8_t percent)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const uint8_t before = settings_.brightness_percent;
            for (const uint8_t level : kBrightnessLevels)
            {
                if (percent == level)
                {
                    settings_.brightness_percent = percent;
                    break;
                }
            }
            return std::make_pair(before, settings_.brightness_percent);
        }

        std::pair<bool, bool> toggleAutoDim()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool before = settings_.auto_dim;
            settings_.auto_dim = !settings_.auto_dim;
            return std::make_pair(before, settings_.auto_dim);
        }

        std::pair<Ui::OrientationMode, Ui::OrientationMode> toggleOrientation()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const Ui::OrientationMode before = settings_.orientation;
            settings_.orientation = before == Ui::OrientationMode::HeadingUp
                ? Ui::OrientationMode::NorthUp
                : Ui::OrientationMode::HeadingUp;
            return std::make_pair(before, settings_.orientation);
        }

        std::pair<bool, bool> toggleTimer()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = std::chrono::steady_clock::now();
            const bool before = timer_paused_;
            if (timer_paused_)
            {
                paused_total_ += now - timer_pause_time_;
                timer_paused_ = false;
            }
            else
            {
                timer_pause_time_ = now;
                timer_paused_ = true;
            }
            return std::make_pair(before, timer_paused_);
        }

        std::pair<uint32_t, uint32_t> resetTimer()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = std::chrono::steady_clock::now();
            const uint32_t before = elapsedSecondsLocked(now);
            resetTimerState(now);
            return std::make_pair(before, 0u);
        }

        Ui::Model buildModel() const
        {
            Ui::Model model;
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = std::chrono::steady_clock::now();

            model.settings = settings_;
            model.timer_paused = timer_paused_;
            model.elapsed_seconds = elapsedSecondsLocked(now);

            if (latest_navigation_.has_value())
            {
                const Navigation::NavigationState &navigation = latest_navigation_.value();
                model.speed_kph = navigation.speed_kph;
                model.heading_deg = navigation.heading_deg;
                model.altitude_m = navigation.altitude_m;
                model.temperature_c = navigation.temperature_c;
                model.gnss_valid = navigation.has_gnss;
                model.position_valid = navigation.position_valid;
                model.heading_valid = navigation.heading_valid;
                model.clock_valid = navigation.clock_valid;
                model.altitude_valid =
                    navigation.has_gnss
                    && navigation.fix_type == Navigation::NavFixType::FIX_3D;
                model.hour = navigation.local_hour;
                model.minute = navigation.local_minute;
                model.moving = navigation.moving;

                switch (navigation.fix_type)
                {
                    case Navigation::NavFixType::FIX_3D:
                        model.fix = Ui::FixState::Fix3D;
                        break;
                    case Navigation::NavFixType::FIX_2D:
                        model.fix = Ui::FixState::Fix2D;
                        break;
                    case Navigation::NavFixType::NO_FIX:
                    case Navigation::NavFixType::UNKNOWN:
                    default:
                        model.fix = Ui::FixState::NoFix;
                        break;
                }
            }

            if (latest_ride_.has_value())
            {
                const Ride::RideMetrics &ride = latest_ride_.value();
                model.ride_valid = true;
                model.trip_km = ride.trip_km;
                model.odometer_km = ride.odometer_km;
                model.moving = ride.moving;
            }

            model.track.reserve(track_points_.size());
            for (const Ui::TrackPoint &point : track_points_)
            {
                model.track.push_back(Ui::TrackPoint{point.latitude, point.longitude});
            }

            return model;
        }

    private:
        void resetTimerState(const std::chrono::steady_clock::time_point now)
        {
            timer_start_ = now;
            timer_paused_ = false;
            timer_pause_time_ = now;
            paused_total_ = std::chrono::steady_clock::duration::zero();
        }

        uint32_t elapsedSecondsLocked(
            const std::chrono::steady_clock::time_point now) const
        {
            const std::chrono::steady_clock::time_point end =
                timer_paused_ ? timer_pause_time_ : now;
            const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                end - timer_start_ - paused_total_);
            if (elapsed.count() <= 0)
            {
                return 0u;
            }
            if (elapsed.count() > static_cast<int64_t>(UINT32_MAX))
            {
                return UINT32_MAX;
            }
            return static_cast<uint32_t>(elapsed.count());
        }

        mutable std::mutex mutex_;
        std::optional<Navigation::NavigationState> latest_navigation_;
        std::optional<Ride::RideMetrics> latest_ride_;
        Ui::Settings settings_;
        std::vector<Ui::TrackPoint> track_points_;
        std::chrono::steady_clock::time_point timer_start_;
        std::chrono::steady_clock::time_point timer_pause_time_;
        std::chrono::steady_clock::duration paused_total_;
        bool timer_paused_ = false;
};
}  // namespace

class UiProxy::Impl
{
    public:
        bool start(UiProxy &owner,
                   ScreenDriver &screen,
                   InputDriver &input,
                   uint16_t width,
                   uint16_t height)
        {
            if (running_.load(std::memory_order_acquire))
            {
                return true;
            }

            if (width == 0 || height == 0)
            {
                PLATFORM_LOGE(kUiProxyLogTag,
                              "UI proxy start failed: invalid size %ux%u.",
                              static_cast<unsigned int>(width),
                              static_cast<unsigned int>(height));
                return false;
            }

            if (!screen.isInitialized())
            {
                PLATFORM_LOGE(kUiProxyLogTag,
                              "UI proxy start failed: screen is not initialized.");
                return false;
            }

            owner_ = &owner;
            screen_ = &screen;
            input_ = &input;
            /* Every start gets a fresh store. Subscription callbacks receive
             * only a weak reference, so a callback still in flight from a
             * previous start can never reach this new store or the Impl. */
            store_ = std::make_shared<UiStore>();
            const std::shared_ptr<UiStore> store = store_;

            view_ = std::make_unique<Ui::LvglUi>();
            if (!view_->initialize(*owner_, width, height))
            {
                PLATFORM_LOGE(kUiProxyLogTag, "UI view initialize failed.");
                view_.reset();
                store_.reset();
                clearDependencies();
                return false;
            }
            view_initialized_ = true;

            const std::weak_ptr<UiStore> weak_store = store;
            navigation_subscription_id_ =
                Navigation::NavigationStateService::instance().subscribe(
                    [weak_store](const Navigation::NavigationState &state) {
                        if (const std::shared_ptr<UiStore> locked = weak_store.lock())
                        {
                            locked->onNavigationState(state);
                        }
                    });
            ride_subscription_id_ = Ride::OdoTripService::instance().subscribe(
                [weak_store](const Ride::RideMetrics &metrics) {
                    if (const std::shared_ptr<UiStore> locked = weak_store.lock())
                    {
                        locked->onRideMetrics(metrics);
                    }
                });

            if (navigation_subscription_id_
                    == Navigation::NavigationStateService::kInvalidSubscriptionId
                || ride_subscription_id_
                    == Ride::OdoTripService::kInvalidSubscriptionId)
            {
                PLATFORM_LOGE(kUiProxyLogTag,
                              "UI proxy start failed: service subscription failed.");
                unsubscribeAll();
                shutdownView();
                store_.reset();
                clearDependencies();
                return false;
            }

            /* 订阅后先取一次最新值，避免首个 Model 为空等下一次发布。 */
            const auto navigation =
                Navigation::NavigationStateService::instance().getLatestState();
            if (navigation.has_value())
            {
                store->onNavigationState(navigation.value());
            }
            const auto ride = Ride::OdoTripService::instance().getLatestMetrics();
            if (ride.has_value())
            {
                store->onRideMetrics(ride.value());
            }

            running_.store(true, std::memory_order_release);
            PLATFORM_LOGI(kUiProxyLogTag,
                          "UI proxy started: %ux%u RGB565 view=LvglUi.",
                          static_cast<unsigned int>(width),
                          static_cast<unsigned int>(height));
            return true;
        }

        void stop()
        {
            const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
            const bool has_resources =
                view_ != nullptr
                || navigation_subscription_id_
                    != Navigation::NavigationStateService::kInvalidSubscriptionId
                || ride_subscription_id_ != Ride::OdoTripService::kInvalidSubscriptionId
                || screen_ != nullptr
                || store_ != nullptr;
            if (!has_resources)
            {
                return;
            }

            unsubscribeAll();
            shutdownView();
            store_.reset();
            clearDependencies();
            if (was_running)
            {
                PLATFORM_LOGI(kUiProxyLogTag, "UI proxy stopped.");
            }
        }

        bool isRunning() const
        {
            return running_.load(std::memory_order_acquire);
        }

        UiRunResult run()
        {
            UiRunResult result;
            if (!running_.load(std::memory_order_acquire) || view_ == nullptr)
            {
                return result;
            }

            /* Keep the store alive for this whole pass even if a concurrent
             * stop() drops the owner's reference. */
            const std::shared_ptr<UiStore> store = store_;
            if (!store)
            {
                return result;
            }

            size_t processed_events = 0;
            if (input_ != nullptr)
            {
                Ui::InputEvent event;
                while (processed_events < kMaxInputEventsPerRun && input_->read(event))
                {
                    ++processed_events;
                    result.input_activity = true;
                    const std::optional<Ui::Command> command = view_->handleInput(event);
                    if (command.has_value())
                    {
                        applyCommand(command.value(), *store);
                    }
                }
            }

            const Ui::Model model = store->buildModel();
            view_->update(model);

            const Ui::Settings settings = store->currentSettings();
            result.ok = true;
            result.brightness_percent = settings.brightness_percent;
            result.auto_dim_enabled = settings.auto_dim;
            return result;
        }

        bool present(const Ui::Rect &area, const uint16_t *rgb565_pixels)
        {
            if (screen_ == nullptr)
            {
                return false;
            }
            return screen_->present(area, rgb565_pixels);
        }

        static void *allocateBuffer(const size_t bytes)
        {
            if (bytes == 0)
            {
                return nullptr;
            }

            void *ptr = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (ptr == nullptr)
            {
                ptr = heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
            }
            return ptr;
        }

        static void freeBuffer(void *ptr)
        {
            if (ptr != nullptr)
            {
                heap_caps_free(ptr);
            }
        }

        Ui::MapOverlay fetchMapOverlay(const Ui::MapOverlayRequest &request)
        {
            Ui::MapOverlay overlay;
            if (!request.position_valid || request.width_px == 0
                || request.height_px == 0)
            {
                return overlay;
            }

            const std::shared_ptr<UiStore> store = store_;
            if (!store)
            {
                return overlay;
            }
            const Ui::Settings settings = store->currentSettings();
            const bool heading_up = request.heading_up
                && settings.orientation == Ui::OrientationMode::HeadingUp
                && store->headingValid();

            Navigation::OfflineMapViewportRequest map_request;
            map_request.center_lat_wgs84 = request.latitude;
            map_request.center_lon_wgs84 = request.longitude;
            map_request.viewport_width_px = request.width_px;
            map_request.viewport_height_px = request.height_px;
            map_request.heading_valid = heading_up;
            map_request.heading_deg = request.heading_deg;

            Navigation::OfflineMapViewportResponse response =
                Navigation::OfflineMapService::instance().evaluateViewport(map_request);

            if (response.road_overlay_state
                    != Navigation::OfflineMapRoadOverlayState::READY
                || response.road_overlay_format
                    != Navigation::OfflineMapRoadOverlayFormat::BITMAP_1BPP_VIEW
                || response.road_overlay_width_px == 0
                || response.road_overlay_height_px == 0)
            {
                return overlay;
            }

            const size_t row_bytes =
                (static_cast<size_t>(response.road_overlay_width_px) + 7u) / 8u;
            const size_t expected_bytes =
                row_bytes * static_cast<size_t>(response.road_overlay_height_px);
            if (response.road_overlay_payload.size() < expected_bytes)
            {
                return overlay;
            }

            overlay.state = 1;
            overlay.width_px = response.road_overlay_width_px;
            overlay.height_px = response.road_overlay_height_px;
            overlay.pixels = std::move(response.road_overlay_payload);
            overlay.heading_up =
                response.orientation_mode
                == Navigation::OfflineMapOrientationMode::HEADING_UP;
            return overlay;
        }

    private:
        void shutdownView()
        {
            if (view_ != nullptr)
            {
                if (view_initialized_)
                {
                    view_->shutdown();
                }
                view_.reset();
            }
            view_initialized_ = false;
        }

        void unsubscribeAll()
        {
            if (navigation_subscription_id_
                != Navigation::NavigationStateService::kInvalidSubscriptionId)
            {
                if (!Navigation::NavigationStateService::instance().unsubscribe(
                        navigation_subscription_id_))
                {
                    PLATFORM_LOGW(kUiProxyLogTag,
                                  "Failed to unsubscribe navigation state.");
                }
                navigation_subscription_id_ =
                    Navigation::NavigationStateService::kInvalidSubscriptionId;
            }

            if (ride_subscription_id_ != Ride::OdoTripService::kInvalidSubscriptionId)
            {
                if (!Ride::OdoTripService::instance().unsubscribe(ride_subscription_id_))
                {
                    PLATFORM_LOGW(kUiProxyLogTag, "Failed to unsubscribe ride metrics.");
                }
                ride_subscription_id_ = Ride::OdoTripService::kInvalidSubscriptionId;
            }
        }

        void clearDependencies()
        {
            owner_ = nullptr;
            screen_ = nullptr;
            input_ = nullptr;
        }

        void applyCommand(const Ui::Command &command, UiStore &store)
        {
            switch (command.type)
            {
                case Ui::CommandType::CycleBrightness:
                {
                    const auto change = store.cycleBrightness();
                    PLATFORM_LOGI(kUiProxyLogTag,
                                  "command=CycleBrightness value=%u->%u",
                                  static_cast<unsigned int>(change.first),
                                  static_cast<unsigned int>(change.second));
                    break;
                }
                case Ui::CommandType::SetBrightness:
                {
                    const auto change = store.setBrightness(command.brightness_percent);
                    PLATFORM_LOGI(kUiProxyLogTag,
                                  "command=SetBrightness value=%u->%u",
                                  static_cast<unsigned int>(change.first),
                                  static_cast<unsigned int>(change.second));
                    break;
                }
                case Ui::CommandType::ToggleAutoDim:
                {
                    const auto change = store.toggleAutoDim();
                    PLATFORM_LOGI(kUiProxyLogTag,
                                  "command=ToggleAutoDim value=%d->%d",
                                  change.first ? 1 : 0,
                                  change.second ? 1 : 0);
                    break;
                }
                case Ui::CommandType::ToggleOrientation:
                {
                    const auto change = store.toggleOrientation();
                    PLATFORM_LOGI(kUiProxyLogTag,
                                  "command=ToggleOrientation value=%s->%s",
                                  orientationName(change.first),
                                  orientationName(change.second));
                    break;
                }
                case Ui::CommandType::ToggleTimer:
                {
                    const auto change = store.toggleTimer();
                    PLATFORM_LOGI(kUiProxyLogTag,
                                  "command=ToggleTimer value=%s->%s",
                                  timerStateName(change.first),
                                  timerStateName(change.second));
                    break;
                }
                case Ui::CommandType::ResetTimer:
                {
                    const auto change = store.resetTimer();
                    PLATFORM_LOGI(kUiProxyLogTag,
                                  "command=ResetTimer value=%u->%u",
                                  static_cast<unsigned int>(change.first),
                                  static_cast<unsigned int>(change.second));
                    break;
                }
                case Ui::CommandType::None:
                default:
                    break;
            }
        }

        UiProxy *owner_ = nullptr;
        ScreenDriver *screen_ = nullptr;
        InputDriver *input_ = nullptr;
        std::unique_ptr<Ui::View> view_;
        bool view_initialized_ = false;
        std::shared_ptr<UiStore> store_;
        Navigation::NavigationStateService::SubscriptionId navigation_subscription_id_ =
            Navigation::NavigationStateService::kInvalidSubscriptionId;
        Ride::OdoTripService::SubscriptionId ride_subscription_id_ =
            Ride::OdoTripService::kInvalidSubscriptionId;
        std::atomic<bool> running_{false};
};

UiProxy::UiProxy()
    : impl_(std::make_unique<Impl>())
{
}

UiProxy::~UiProxy()
{
    stop();
}

bool UiProxy::start(ScreenDriver &screen,
                    InputDriver &input,
                    const uint16_t width,
                    const uint16_t height)
{
    return impl_->start(*this, screen, input, width, height);
}

void UiProxy::stop()
{
    if (impl_ != nullptr)
    {
        impl_->stop();
    }
}

bool UiProxy::isRunning() const
{
    return impl_ != nullptr && impl_->isRunning();
}

UiRunResult UiProxy::run()
{
    return impl_ != nullptr ? impl_->run() : UiRunResult{};
}

bool UiProxy::present(const Ui::Rect &area, const uint16_t *rgb565_pixels)
{
    return impl_ != nullptr && impl_->present(area, rgb565_pixels);
}

void *UiProxy::allocateBuffer(const size_t bytes)
{
    return Impl::allocateBuffer(bytes);
}

void UiProxy::freeBuffer(void *ptr)
{
    Impl::freeBuffer(ptr);
}

Ui::MapOverlay UiProxy::fetchMapOverlay(const Ui::MapOverlayRequest &request)
{
    return impl_ != nullptr ? impl_->fetchMapOverlay(request) : Ui::MapOverlay{};
}
}  // namespace Hmi
