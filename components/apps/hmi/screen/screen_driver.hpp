#pragma once

#include <cstdint>

#include "ui/ui_types.hpp"

namespace Hmi
{
/* HMI 内唯一直接访问 display_dev_* 的类。
 *
 * 负责面板初始化/释放、分辨率查询、RGB565 区域呈现、清屏和背光 PWM 设置。
 * 不包含任何 LVGL、单色量化或调度逻辑。 */
class ScreenDriver final
{
    public:
        ScreenDriver() = default;
        ~ScreenDriver();

        ScreenDriver(const ScreenDriver &) = delete;
        ScreenDriver &operator=(const ScreenDriver &) = delete;
        ScreenDriver(ScreenDriver &&) = delete;
        ScreenDriver &operator=(ScreenDriver &&) = delete;

        bool initialize();
        void shutdown();

        bool isInitialized() const
        {
            return initialized_;
        }

        uint16_t width() const
        {
            return width_;
        }

        uint16_t height() const
        {
            return height_;
        }

        /* area 为半开区间像素坐标；rgb565_pixels 为 area 内逐行排列的主机序
         * RGB565 数据。边界非法、未初始化或底层传输失败时返回 false。 */
        bool present(const Ui::Rect &area, const uint16_t *rgb565_pixels);

        bool clear();

        /* percent 会被钳制到 0..100；0 为全黑，100 为面板最大亮度。 */
        bool setBacklightPercent(uint8_t percent);

    private:
        bool shouldLogPresentFailure();

        bool initialized_ = false;
        uint16_t width_ = 0;
        uint16_t height_ = 0;
        int64_t last_present_error_log_ms_ = -1;
};
}  // namespace Hmi
