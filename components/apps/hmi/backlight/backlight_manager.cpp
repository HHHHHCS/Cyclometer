#include "backlight/backlight_manager.hpp"

#include <algorithm>
#include <cstdint>

#include "screen/screen_driver.hpp"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kBacklightLogTag[] = "hmi_backlight";
constexpr uint64_t kTransitionLogMinIntervalMs = 1000;
}  // namespace

namespace Hmi
{
BacklightManager::BacklightManager(ScreenDriver &screen)
    : screen_(&screen)
{
}

BacklightManager::~BacklightManager()
{
    shutdown();
}

bool BacklightManager::initialize()
{
    if (initialized_)
    {
        return true;
    }

    if (screen_ == nullptr || !screen_->isInitialized())
    {
        PLATFORM_LOGE(kBacklightLogTag,
                      "Backlight init failed: screen is not initialized.");
        return false;
    }

    user_brightness_percent_ = kDefaultUserBrightnessPercent;
    applied_brightness_percent_ = 0;
    auto_dim_enabled_ = false;
    dimmed_ = false;
    active_ = false;
    last_activity_ms_ = 0;
    has_transition_log_ = false;
    last_transition_log_ms_ = 0;

    /* 上电保持黑屏，避免面板初始化期间显示随机内容。 */
    if (!screen_->setBacklightPercent(0))
    {
        PLATFORM_LOGE(kBacklightLogTag,
                      "Backlight init failed: could not force output to 0%%.");
        return false;
    }

    initialized_ = true;
    PLATFORM_LOGI(kBacklightLogTag,
                  "Backlight initialized: output=0%% user=%u%% auto_dim=%s timeout=%llu ms dim=%u%%.",
                  static_cast<unsigned int>(user_brightness_percent_),
                  auto_dim_enabled_ ? "on" : "off",
                  static_cast<unsigned long long>(kAutoDimTimeoutMs),
                  static_cast<unsigned int>(kAutoDimBrightnessPercent));
    return true;
}

void BacklightManager::shutdown()
{
    if (!initialized_)
    {
        return;
    }

    if (screen_ != nullptr && screen_->isInitialized()
        && applied_brightness_percent_ != 0
        && !screen_->setBacklightPercent(0))
    {
        PLATFORM_LOGW(kBacklightLogTag, "Failed to darken backlight during shutdown.");
    }

    initialized_ = false;
    active_ = false;
    dimmed_ = false;
    applied_brightness_percent_ = 0;
    has_transition_log_ = false;
    PLATFORM_LOGI(kBacklightLogTag, "Backlight shutdown: output=0%%.");
}

uint8_t BacklightManager::dimTargetLocked() const
{
    return std::min<uint8_t>(kAutoDimBrightnessPercent, user_brightness_percent_);
}

bool BacklightManager::applyBrightness(const uint8_t percent)
{
    if (!initialized_ || screen_ == nullptr)
    {
        return false;
    }

    if (applied_brightness_percent_ == percent)
    {
        return true;
    }

    if (!screen_->setBacklightPercent(percent))
    {
        return false;
    }

    applied_brightness_percent_ = percent;
    return true;
}

void BacklightManager::logTransition(const char *event,
                                     const uint8_t output_percent,
                                     const uint64_t now_ms)
{
    if (has_transition_log_
        && now_ms >= last_transition_log_ms_
        && now_ms - last_transition_log_ms_ < kTransitionLogMinIntervalMs)
    {
        return;
    }

    has_transition_log_ = true;
    last_transition_log_ms_ = now_ms;
    PLATFORM_LOGI(kBacklightLogTag,
                  "Backlight %s: output=%u%% user=%u%% auto_dim=%s.",
                  event,
                  static_cast<unsigned int>(output_percent),
                  static_cast<unsigned int>(user_brightness_percent_),
                  auto_dim_enabled_ ? "on" : "off");
}

void BacklightManager::activate(const uint64_t now_ms)
{
    if (!initialized_ || active_)
    {
        return;
    }

    active_ = true;
    dimmed_ = false;
    last_activity_ms_ = now_ms;
    (void)applyBrightness(user_brightness_percent_);
    PLATFORM_LOGI(kBacklightLogTag,
                  "Backlight activated after first frame: output=%u%% user=%u%% auto_dim=%s.",
                  static_cast<unsigned int>(applied_brightness_percent_),
                  static_cast<unsigned int>(user_brightness_percent_),
                  auto_dim_enabled_ ? "on" : "off");
}

void BacklightManager::setUserBrightness(uint8_t percent)
{
    if (percent > 100u)
    {
        percent = 100u;
    }

    if (percent == user_brightness_percent_)
    {
        return;
    }

    const uint8_t previous = user_brightness_percent_;
    user_brightness_percent_ = percent;

    if (initialized_ && active_)
    {
        const uint8_t target = dimmed_ ? dimTargetLocked() : user_brightness_percent_;
        (void)applyBrightness(target);
    }

    PLATFORM_LOGD(kBacklightLogTag,
                  "User brightness %u%% -> %u%% (output=%u%%, dimmed=%d).",
                  static_cast<unsigned int>(previous),
                  static_cast<unsigned int>(user_brightness_percent_),
                  static_cast<unsigned int>(applied_brightness_percent_),
                  dimmed_ ? 1 : 0);
}

void BacklightManager::setAutoDim(const bool enabled, const uint64_t now_ms)
{
    if (enabled == auto_dim_enabled_)
    {
        return;
    }

    auto_dim_enabled_ = enabled;
    if (enabled)
    {
        /* 从关闭切到开启时重新开始空闲计时，避免立即变暗。 */
        last_activity_ms_ = now_ms;
        PLATFORM_LOGI(kBacklightLogTag, "Auto dim enabled.");
        return;
    }

    if (initialized_ && active_ && dimmed_)
    {
        dimmed_ = false;
        (void)applyBrightness(user_brightness_percent_);
        logTransition("restore(auto-dim off)", applied_brightness_percent_, now_ms);
    }
    else
    {
        PLATFORM_LOGI(kBacklightLogTag, "Auto dim disabled.");
    }
}

void BacklightManager::noteUserActivity(const uint64_t now_ms)
{
    if (!initialized_)
    {
        return;
    }

    last_activity_ms_ = now_ms;
    if (!active_ || !dimmed_)
    {
        return;
    }

    dimmed_ = false;
    (void)applyBrightness(user_brightness_percent_);
    logTransition("restore(input)", applied_brightness_percent_, now_ms);
}

void BacklightManager::tick(const uint64_t now_ms)
{
    if (!initialized_ || !active_)
    {
        return;
    }

    if (!dimmed_)
    {
        if (auto_dim_enabled_
            && now_ms >= last_activity_ms_
            && now_ms - last_activity_ms_ >= kAutoDimTimeoutMs)
        {
            dimmed_ = true;
            (void)applyBrightness(dimTargetLocked());
            logTransition("dim(idle)", applied_brightness_percent_, now_ms);
        }
        return;
    }

    /* 调光期间用户亮度可能被命令改低，始终跟踪不超过用户亮度的目标。 */
    const uint8_t target = dimTargetLocked();
    if (auto_dim_enabled_)
    {
        (void)applyBrightness(target);
    }
    else
    {
        dimmed_ = false;
        (void)applyBrightness(user_brightness_percent_);
    }
}
}  // namespace Hmi
