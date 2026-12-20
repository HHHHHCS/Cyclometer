#pragma once

#include <cstdint>

namespace Hmi
{
class ScreenDriver;

/* 屏幕背光策略拥有者：用户亮度、自动调光、空闲计时与最终 PWM 输出。
 *
 * 策略：
 *  - 用户亮度默认 100%（高亮日光优先），可设为 0..100（UI 在
 *    {40,60,80,100} 间循环）；
 *  - auto-dim 默认关闭；用户开启后，20s 无有效按键降到 50%（不超过用户亮度）；
 *  - 任意有效按键立即恢复用户亮度；关闭 auto-dim 立即恢复；
 *  - initialize() 先把背光置 0；首帧完成后由 activate(now_ms) 点亮。
 * 所有时间参数都是同一单调毫秒时钟（steady_clock），由 monitor 传入。 */
class BacklightManager final
{
    public:
        static constexpr uint8_t kDefaultUserBrightnessPercent = 100;
        static constexpr uint8_t kAutoDimBrightnessPercent = 50;
        static constexpr uint64_t kAutoDimTimeoutMs = 20000;

        explicit BacklightManager(ScreenDriver &screen);
        ~BacklightManager();

        BacklightManager(const BacklightManager &) = delete;
        BacklightManager &operator=(const BacklightManager &) = delete;
        BacklightManager(BacklightManager &&) = delete;
        BacklightManager &operator=(BacklightManager &&) = delete;

        bool initialize();
        void shutdown();

        bool isInitialized() const
        {
            return initialized_;
        }

        bool isActive() const
        {
            return active_;
        }

        bool isDimmed() const
        {
            return dimmed_;
        }

        bool autoDimEnabled() const
        {
            return auto_dim_enabled_;
        }

        uint8_t userBrightness() const
        {
            return user_brightness_percent_;
        }

        uint8_t appliedBrightness() const
        {
            return applied_brightness_percent_;
        }

        /* 首帧渲染完成后调用；在此之前硬件输出保持 0。 */
        void activate(uint64_t now_ms);

        /* 更新用户亮度；激活且未调光时立即应用，调光中保持不超过 50%。 */
        void setUserBrightness(uint8_t percent);

        /* 切换 auto-dim；关闭时若正处于调光状态则立即恢复用户亮度。 */
        void setAutoDim(bool enabled, uint64_t now_ms);

        /* 有效按键输入：刷新空闲计时并在调光时立即恢复用户亮度。 */
        void noteUserActivity(uint64_t now_ms);

        /* 周期调用：检查 20s 空闲阈值并刷新调光目标。 */
        void tick(uint64_t now_ms);

    private:
        uint8_t dimTargetLocked() const;
        bool applyBrightness(uint8_t percent);
        void logTransition(const char *event, uint8_t output_percent, uint64_t now_ms);

        ScreenDriver *screen_ = nullptr;
        bool initialized_ = false;
        bool active_ = false;
        uint8_t user_brightness_percent_ = kDefaultUserBrightnessPercent;
        uint8_t applied_brightness_percent_ = 0;
        bool auto_dim_enabled_ = false;
        bool dimmed_ = false;
        uint64_t last_activity_ms_ = 0;
        bool has_transition_log_ = false;
        uint64_t last_transition_log_ms_ = 0;
};
}  // namespace Hmi
