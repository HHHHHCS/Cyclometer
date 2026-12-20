#include "screen/screen_driver.hpp"

#include <cstdint>

#include "display.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

namespace
{
constexpr char kScreenLogTag[] = "hmi_screen";
constexpr int64_t kPresentErrorLogIntervalMs = 5000;
}  // namespace

namespace Hmi
{
ScreenDriver::~ScreenDriver()
{
    shutdown();
}

bool ScreenDriver::initialize()
{
    if (initialized_)
    {
        return true;
    }

    width_ = 0;
    height_ = 0;
    last_present_error_log_ms_ = -1;

    if (display_dev_init(DISPLAY_DEV_0) != 0)
    {
        PLATFORM_LOGE(kScreenLogTag, "display_dev_init failed.");
        return false;
    }

    uint16_t width = 0;
    uint16_t height = 0;
    if (display_dev_get_resolution(DISPLAY_DEV_0, &width, &height) != 0
        || width == 0
        || height == 0)
    {
        PLATFORM_LOGE(kScreenLogTag,
                      "display_dev_get_resolution failed (width=%u height=%u).",
                      static_cast<unsigned int>(width),
                      static_cast<unsigned int>(height));
        display_dev_deinit(DISPLAY_DEV_0);
        return false;
    }

    width_ = width;
    height_ = height;
    initialized_ = true;
    PLATFORM_LOGI(kScreenLogTag,
                  "Screen ready: %ux%u RGB565, backlight starts dark.",
                  static_cast<unsigned int>(width_),
                  static_cast<unsigned int>(height_));
    return true;
}

void ScreenDriver::shutdown()
{
    if (!initialized_)
    {
        return;
    }

    display_dev_deinit(DISPLAY_DEV_0);
    initialized_ = false;
    width_ = 0;
    height_ = 0;
    last_present_error_log_ms_ = -1;
    PLATFORM_LOGI(kScreenLogTag, "Screen released.");
}

bool ScreenDriver::shouldLogPresentFailure()
{
    const int64_t now_ms = platformTimeNowUs() / 1000;
    if (last_present_error_log_ms_ >= 0
        && now_ms - last_present_error_log_ms_ < kPresentErrorLogIntervalMs)
    {
        return false;
    }

    last_present_error_log_ms_ = now_ms;
    return true;
}

bool ScreenDriver::present(const Ui::Rect &area,
                           const uint16_t *rgb565_pixels)
{
    if (!initialized_ || rgb565_pixels == nullptr)
    {
        if (shouldLogPresentFailure())
        {
            PLATFORM_LOGW(kScreenLogTag,
                          "present rejected: initialized=%d pixels=%p.",
                          initialized_ ? 1 : 0,
                          static_cast<const void *>(rgb565_pixels));
        }
        return false;
    }

    if (area.x1 >= area.x2 || area.y1 >= area.y2
        || area.x2 > width_ || area.y2 > height_)
    {
        if (shouldLogPresentFailure())
        {
            PLATFORM_LOGW(kScreenLogTag,
                          "present rejected out-of-bounds area: x=%u..%u y=%u..%u screen=%ux%u.",
                          static_cast<unsigned int>(area.x1),
                          static_cast<unsigned int>(area.x2),
                          static_cast<unsigned int>(area.y1),
                          static_cast<unsigned int>(area.y2),
                          static_cast<unsigned int>(width_),
                          static_cast<unsigned int>(height_));
        }
        return false;
    }

    const int ret = display_dev_draw_bitmap(DISPLAY_DEV_0,
                                            area.x1,
                                            area.y1,
                                            area.x2,
                                            area.y2,
                                            rgb565_pixels);
    if (ret != 0)
    {
        if (shouldLogPresentFailure())
        {
            PLATFORM_LOGW(kScreenLogTag,
                          "display_dev_draw_bitmap failed: area=%u,%u..%u,%u code=%d (throttled).",
                          static_cast<unsigned int>(area.x1),
                          static_cast<unsigned int>(area.y1),
                          static_cast<unsigned int>(area.x2),
                          static_cast<unsigned int>(area.y2),
                          ret);
        }
        return false;
    }

    return true;
}

bool ScreenDriver::clear()
{
    if (!initialized_)
    {
        return false;
    }

    const int ret = display_dev_clear(DISPLAY_DEV_0);
    if (ret != 0)
    {
        PLATFORM_LOGE(kScreenLogTag, "display_dev_clear failed, code=%d.", ret);
        return false;
    }

    return true;
}

bool ScreenDriver::setBacklightPercent(uint8_t percent)
{
    if (!initialized_)
    {
        return false;
    }

    if (percent > 100u)
    {
        percent = 100u;
    }

    const int ret = display_dev_set_backlight(DISPLAY_DEV_0, percent);
    if (ret != 0)
    {
        PLATFORM_LOGE(kScreenLogTag,
                      "display_dev_set_backlight(%u) failed, code=%d.",
                      static_cast<unsigned int>(percent),
                      ret);
        return false;
    }

    return true;
}
}  // namespace Hmi
