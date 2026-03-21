#include "lvgl_proxy.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "esp_heap_caps.h"
#include "esp_pthread.h"

extern "C"
{
#include "lvgl.h"
}

#include "display.h"
#include "input.h"
#include "navigation/offline_map_service.h"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kLvglProxyLogTag[] = "hmi_lvgl";
constexpr auto kRenderInterval = std::chrono::milliseconds(20);
constexpr auto kInputReadIdleInterval = std::chrono::milliseconds(20);
constexpr auto kMapRefreshInterval = std::chrono::milliseconds(120);
constexpr uint32_t kLvglDrawBufferLines = 24;
constexpr int kUtcOffsetHours = 8;
constexpr size_t kTrackPointMaxCount = 256;

constexpr uint16_t kPagePadding = 4;
constexpr uint16_t kTopPanelHeight = 54;
constexpr uint16_t kBottomPanelHeight = 40;
constexpr uint16_t kBottomPanelBottomPadding = 4;
constexpr uint16_t kMapTopGap = 2;
constexpr uint16_t kMapBottomGap = 2;
constexpr uint16_t kMapCanvasMarginMin = 4;
constexpr uint16_t kMapCanvasMarginMax = 8;

constexpr std::array<uint8_t, 3> kThresholdOptions = {96, 128, 160};
constexpr float kPi = 3.14159265358979323846f;
constexpr size_t kLvglThreadStackSize = 16384;

uint16_t computeMapCanvasMargin(const uint16_t width,
                                const uint16_t height)
{
    const uint16_t min_dim = std::min(width, height);
    uint16_t margin = min_dim / 12u;

    if (margin < kMapCanvasMarginMin)
    {
        margin = kMapCanvasMarginMin;
    }

    if (margin > kMapCanvasMarginMax)
    {
        margin = kMapCanvasMarginMax;
    }

    return margin;
}

#include "lvgl_proxy_router.inc"
#include "lvgl_proxy_store.inc"




class MonoFrameBuffer
{
    public:
        MonoFrameBuffer()
            : width_(0)
            , height_(0)
            , byte_size_(0)
            , bits_(nullptr)
        {
        }

        ~MonoFrameBuffer()
        {
            deinit();
        }

        bool init(const uint16_t width,
                  const uint16_t height)
        {
            deinit();

            width_ = width;
            height_ = height;
            byte_size_ = (size_t)width_ * (size_t)height_;
            byte_size_ = (byte_size_ + 7u) / 8u;

            bits_ = static_cast<uint8_t *>(heap_caps_malloc(byte_size_, MALLOC_CAP_8BIT));
            if (bits_ == nullptr)
            {
                width_ = 0;
                height_ = 0;
                byte_size_ = 0;
                return false;
            }

            (void)memset(bits_, 0xFF, byte_size_);
            return true;
        }

        void deinit()
        {
            if (bits_ != nullptr)
            {
                heap_caps_free(bits_);
                bits_ = nullptr;
            }

            width_ = 0;
            height_ = 0;
            byte_size_ = 0;
        }

        bool quantizeArea(const uint16_t x_start,
                          const uint16_t y_start,
                          const uint16_t area_width,
                          const uint16_t area_height,
                          const uint16_t *rgb565_src,
                          const uint8_t threshold,
                          const bool invert,
                          uint8_t *area_bits,
                          const uint16_t area_row_bytes,
                          bool *changed)
        {
            uint16_t row;
            const uint16_t required_row_bytes = (uint16_t)((area_width + 7u) / 8u);

            if (rgb565_src == nullptr || area_bits == nullptr
                || changed == nullptr || bits_ == nullptr
                || area_row_bytes < required_row_bytes)
            {
                return false;
            }

            *changed = false;
            (void)memset(area_bits, 0, (size_t)area_row_bytes * area_height);

            for (row = 0; row < area_height; ++row)
            {
                uint16_t column;

                for (column = 0; column < area_width; ++column)
                {
                    const uint32_t local_index = (uint32_t)row * area_width + column;
                    const uint16_t pixel_raw = rgb565_src[local_index];
                    const uint8_t red = (uint8_t)((pixel_raw >> 11) & 0x1F);
                    const uint8_t green = (uint8_t)((pixel_raw >> 5) & 0x3F);
                    const uint8_t blue = (uint8_t)(pixel_raw & 0x1F);

                    const uint8_t red_8 = (uint8_t)((red << 3) | (red >> 2));
                    const uint8_t green_8 = (uint8_t)((green << 2) | (green >> 4));
                    const uint8_t blue_8 = (uint8_t)((blue << 3) | (blue >> 2));

                    const uint8_t luma = (uint8_t)((red_8 * 30u + green_8 * 59u + blue_8 * 11u)
                                                   / 100u);
                    const uint8_t bw_value = invert
                        ? (luma < threshold ? 1u : 0u)
                        : (luma >= threshold ? 1u : 0u);

                    const uint32_t global_pixel_index =
                        (uint32_t)(y_start + row) * width_ + (uint32_t)(x_start + column);

                    const uint32_t bit_byte_index = global_pixel_index / 8u;
                    const uint8_t bit_mask = (uint8_t)(1u << (global_pixel_index % 8u));
                    const uint8_t previous_value = (bits_[bit_byte_index] & bit_mask) != 0 ? 1u : 0u;

                    if (previous_value != bw_value)
                    {
                        if (bw_value)
                        {
                            bits_[bit_byte_index] = (uint8_t)(bits_[bit_byte_index] | bit_mask);
                        }
                        else
                        {
                            bits_[bit_byte_index] = (uint8_t)(bits_[bit_byte_index] & (uint8_t)(~bit_mask));
                        }
                        *changed = true;
                    }

                    if (bw_value)
                    {
                        const size_t area_byte_index =
                            (size_t)row * area_row_bytes + (size_t)(column / 8u);
                        const uint8_t area_bit_mask = (uint8_t)(1u << (column % 8u));
                        area_bits[area_byte_index] =
                            (uint8_t)(area_bits[area_byte_index] | area_bit_mask);
                    }
                }
            }

            return true;
        }

    private:
        uint16_t width_;
        uint16_t height_;
        size_t byte_size_;
        uint8_t *bits_;
};
}  // namespace

namespace Hmi
{
class LvglProxy::Impl
{
    public:
        Impl()
            : render_thread_()
            , input_thread_()
            , stop_flag_(true)
            , running_(false)
            , lvgl_initialized_(false)
            , lv_disp_(nullptr)
            , lv_draw_buf_{}
            , lv_disp_drv_{}
            , lv_draw_buf_1_(nullptr)
            , lv_draw_buf_pixels_(0)
            , display_width_(0)
            , display_height_(0)
            , flush_mono_buffer_(nullptr)
            , flush_mono_capacity_(0)
            , flush_error_logged_(false)
            , input_ready_(false)
            , mono_threshold_(128)
            , mono_invert_(false)
            , force_full_refresh_(true)
            , refresh_policy_(RefreshPolicy::AUTO)
            , flush_submit_count_(0)
            , flush_commit_count_(0)
            , flush_nochange_count_(0)
            , flush_full_commit_count_(0)
            , flush_partial_commit_count_(0)
            , flush_error_count_(0)
            , last_flush_width_(0)
            , last_flush_height_(0)
            , last_commit_mode_(DISPLAY_REFRESH_MODE_PARTIAL)
            , last_commit_valid_(false)
            , root_(nullptr)
            , map_page_(nullptr)
            , settings_page_(nullptr)
            , system_page_(nullptr)
            , speed_label_(nullptr)
            , attitude_label_(nullptr)
            , clock_label_(nullptr)
            , chrono_label_(nullptr)
            , fix_label_(nullptr)
            , mode_label_(nullptr)
            , altitude_label_(nullptr)
            , trip_label_(nullptr)
            , odo_label_(nullptr)
            , map_canvas_(nullptr)
            , map_canvas_buffer_(nullptr)
            , map_canvas_x_(0)
            , map_canvas_y_(0)
            , map_canvas_width_(0)
            , map_canvas_height_(0)
            , map_canvas_margin_(kMapCanvasMarginMin)
            , settings_title_label_(nullptr)
            , settings_orientation_label_(nullptr)
            , settings_invert_label_(nullptr)
            , settings_threshold_label_(nullptr)
            , settings_hint_label_(nullptr)
            , system_title_label_(nullptr)
            , system_backend_label_(nullptr)
            , system_refresh_label_(nullptr)
            , system_flush_label_(nullptr)
            , system_heap_label_(nullptr)
            , system_action_label_(nullptr)
            , system_hint_label_(nullptr)
            , page_dirty_(true)
            , settings_dirty_(true)
            , system_dirty_(true)
            , last_map_refresh_tp_(std::chrono::steady_clock::now())
        {
        }

        ~Impl()
        {
            stop();
        }

        bool start()
        {
            if (running_.load(std::memory_order_acquire))
            {
                return true;
            }

            if (display_dev_init(DISPLAY_DEV_0) != 0)
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Display init failed.");
                return false;
            }

            if (input_dev_init(INPUT_DEV_0) == 0)
            {
                input_ready_ = true;
            }
            else
            {
                PLATFORM_LOGW(kLvglProxyLogTag, "Input init failed, running without key control.");
            }

            if (!initLvgl())
            {
                deinitLvgl();
                if (input_ready_)
                {
                    input_dev_deinit(INPUT_DEV_0);
                    input_ready_ = false;
                }
                display_dev_deinit(DISPLAY_DEV_0);
                return false;
            }

            if (!createUi())
            {
                deinitLvgl();
                if (input_ready_)
                {
                    input_dev_deinit(INPUT_DEV_0);
                    input_ready_ = false;
                }
                display_dev_deinit(DISPLAY_DEV_0);
                return false;
            }

            page_dirty_ = true;
            settings_dirty_ = true;
            system_dirty_ = true;
            refresh_policy_ = RefreshPolicy::AUTO;
            resetFlushStats();
            force_full_refresh_.store(true, std::memory_order_relaxed);
            last_map_refresh_tp_ = std::chrono::steady_clock::now() - kMapRefreshInterval;
            clearPendingInputEvents();

            esp_pthread_cfg_t pthread_cfg = esp_pthread_get_default_config();
            pthread_cfg.stack_size = kLvglThreadStackSize;
            pthread_cfg.thread_name = "hmi_lvgl";
            pthread_cfg.inherit_cfg = false;
            if (esp_pthread_set_cfg(&pthread_cfg) != ESP_OK)
            {
                PLATFORM_LOGW(kLvglProxyLogTag,
                              "Failed to set pthread cfg, continue with default stack.");
            }

            stop_flag_.store(false, std::memory_order_release);
            if (input_ready_)
            {
                input_thread_ = std::thread(&Impl::inputLoop, this);
            }
            render_thread_ = std::thread(&Impl::renderLoop, this);
            running_.store(true, std::memory_order_release);
            PLATFORM_LOGI(kLvglProxyLogTag, "LVGL proxy started.");
            return true;
        }

        void stop()
        {
            if (!running_.load(std::memory_order_acquire)
                && !render_thread_.joinable()
                && !input_thread_.joinable())
            {
                return;
            }

            stop_flag_.store(true, std::memory_order_release);
            pending_input_cv_.notify_one();
            if (input_thread_.joinable())
            {
                input_thread_.join();
            }
            if (render_thread_.joinable())
            {
                render_thread_.join();
            }

            clearPendingInputEvents();

            deinitLvgl();
            if (input_ready_)
            {
                input_dev_deinit(INPUT_DEV_0);
                input_ready_ = false;
            }
            display_dev_deinit(DISPLAY_DEV_0);
            running_.store(false, std::memory_order_release);
            PLATFORM_LOGI(kLvglProxyLogTag, "LVGL proxy stopped.");
        }

        bool isRunning() const
        {
            return running_.load(std::memory_order_acquire);
        }

        void onNavigationState(const Navigation::NavigationState &data)
        {
            store_.onNavigationState(data);
        }

        void onRideMetrics(const Ride::RideMetrics &data)
        {
            store_.onRideMetrics(data);
        }

    private:
        #include "lvgl_proxy_input.inc"

        static void lvglFlushCallback(lv_disp_drv_t *disp_drv,
                                      const lv_area_t *area,
                                      lv_color_t *color_map)
        {
            Impl *self = static_cast<Impl *>(disp_drv->user_data);
            bool changed = false;

            if (self == nullptr || area == nullptr || color_map == nullptr)
            {
                lv_disp_flush_ready(disp_drv);
                return;
            }

            if (area->x1 < 0 || area->y1 < 0 || area->x2 < area->x1 || area->y2 < area->y1)
            {
                lv_disp_flush_ready(disp_drv);
                return;
            }

            const uint16_t x_start = static_cast<uint16_t>(area->x1);
            const uint16_t y_start = static_cast<uint16_t>(area->y1);
            const uint16_t x_end = static_cast<uint16_t>(area->x2 + 1);
            const uint16_t y_end = static_cast<uint16_t>(area->y2 + 1);
            const uint16_t area_width = static_cast<uint16_t>(x_end - x_start);
            const uint16_t area_height = static_cast<uint16_t>(y_end - y_start);
            const uint16_t area_row_bytes = (uint16_t)((area_width + 7u) / 8u);
            const uint32_t area_mono_bytes = (uint32_t)area_row_bytes * area_height;

            if (area_mono_bytes == 0 || area_mono_bytes > self->flush_mono_capacity_)
            {
                lv_disp_flush_ready(disp_drv);
                return;
            }

            if (!self->mono_frame_buffer_.quantizeArea(
                    x_start,
                    y_start,
                    area_width,
                    area_height,
                    reinterpret_cast<const uint16_t *>(color_map),
                    static_cast<uint8_t>(self->mono_threshold_.load(std::memory_order_relaxed)),
                    self->mono_invert_.load(std::memory_order_relaxed),
                    self->flush_mono_buffer_,
                    area_row_bytes,
                    &changed))
            {
                lv_disp_flush_ready(disp_drv);
                return;
            }

            self->last_flush_width_ = area_width;
            self->last_flush_height_ = area_height;

            if (changed)
            {
                const int submit_ret = display_dev_submit_mono_region(DISPLAY_DEV_0,
                                                                      x_start,
                                                                      y_start,
                                                                      x_end,
                                                                      y_end,
                                                                      self->flush_mono_buffer_,
                                                                      area_row_bytes,
                                                                      1);

                const enum DisplayRefreshMode refresh_mode = self->resolveRefreshMode();

                const int commit_ret = submit_ret == 0
                    ? display_dev_commit(DISPLAY_DEV_0, refresh_mode)
                    : 1;

                const int draw_ret = submit_ret == 0 ? commit_ret : submit_ret;

                if (draw_ret != 0)
                {
                    self->flush_error_count_++;
                    if (!self->flush_error_logged_)
                    {
                        PLATFORM_LOGW(kLvglProxyLogTag,
                                      "Display flush failed, code=%d.",
                                      draw_ret);
                        self->flush_error_logged_ = true;
                    }
                }
                else if (self->flush_error_logged_)
                {
                    PLATFORM_LOGI(kLvglProxyLogTag, "Display flush recovered.");
                    self->flush_error_logged_ = false;
                }

                self->flush_submit_count_++;
                if (submit_ret == 0 && commit_ret == 0)
                {
                    self->flush_commit_count_++;
                    if (refresh_mode == DISPLAY_REFRESH_MODE_FULL)
                    {
                        self->flush_full_commit_count_++;
                    }
                    else
                    {
                        self->flush_partial_commit_count_++;
                    }
                    self->last_commit_mode_ = refresh_mode;
                    self->last_commit_valid_ = true;
                }
            }
            else
            {
                self->flush_nochange_count_++;

                if (self->force_full_refresh_.exchange(false, std::memory_order_relaxed))
                {
                    const int commit_ret =
                        display_dev_commit(DISPLAY_DEV_0, DISPLAY_REFRESH_MODE_FULL);
                    if (commit_ret == 0)
                    {
                        if (self->flush_error_logged_)
                        {
                            PLATFORM_LOGI(kLvglProxyLogTag, "Display flush recovered.");
                            self->flush_error_logged_ = false;
                        }
                        self->flush_commit_count_++;
                        self->flush_full_commit_count_++;
                        self->last_commit_mode_ = DISPLAY_REFRESH_MODE_FULL;
                        self->last_commit_valid_ = true;
                    }
                    else
                    {
                        self->flush_error_count_++;
                        if (!self->flush_error_logged_)
                        {
                            PLATFORM_LOGW(kLvglProxyLogTag,
                                          "Display full commit failed, code=%d.",
                                          commit_ret);
                            self->flush_error_logged_ = true;
                        }
                    }
                }
            }

            lv_disp_flush_ready(disp_drv);
        }

        bool initLvgl()
        {
            if (display_dev_get_resolution(DISPLAY_DEV_0,
                                           &display_width_,
                                           &display_height_)
                != 0)
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Failed to get display resolution.");
                return false;
            }

            lv_init();
            lvgl_initialized_ = true;

            lv_draw_buf_pixels_ = (uint32_t)display_width_
                * std::min<uint32_t>(kLvglDrawBufferLines, display_height_);
            lv_draw_buf_1_ = static_cast<lv_color_t *>(
                heap_caps_malloc(lv_draw_buf_pixels_ * sizeof(lv_color_t),
                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));

            if (lv_draw_buf_1_ == nullptr)
            {
                lv_draw_buf_1_ = static_cast<lv_color_t *>(
                    heap_caps_malloc(lv_draw_buf_pixels_ * sizeof(lv_color_t),
                                     MALLOC_CAP_8BIT));
            }

            if (lv_draw_buf_1_ == nullptr)
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Failed to allocate LVGL draw buffer.");
                return false;
            }

            flush_mono_capacity_ = ((uint32_t)display_width_ * display_height_ + 7u) / 8u;
            flush_mono_buffer_ = static_cast<uint8_t *>(
                heap_caps_malloc(flush_mono_capacity_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));

            if (flush_mono_buffer_ == nullptr)
            {
                flush_mono_buffer_ = static_cast<uint8_t *>(
                    heap_caps_malloc(flush_mono_capacity_, MALLOC_CAP_8BIT));
            }

            if (flush_mono_buffer_ == nullptr)
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Failed to allocate mono flush bit buffer.");
                return false;
            }

            if (!mono_frame_buffer_.init(display_width_, display_height_))
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Failed to allocate mono frame buffer.");
                return false;
            }

            lv_disp_draw_buf_init(&lv_draw_buf_,
                                  lv_draw_buf_1_,
                                  nullptr,
                                  lv_draw_buf_pixels_);

            lv_disp_drv_init(&lv_disp_drv_);
            lv_disp_drv_.flush_cb = lvglFlushCallback;
            lv_disp_drv_.draw_buf = &lv_draw_buf_;
            lv_disp_drv_.hor_res = display_width_;
            lv_disp_drv_.ver_res = display_height_;
            lv_disp_drv_.antialiasing = 0;
            lv_disp_drv_.user_data = this;

            lv_disp_ = lv_disp_drv_register(&lv_disp_drv_);
            if (lv_disp_ == nullptr)
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Failed to register LVGL display.");
                return false;
            }

            return true;
        }

        void destroyUi()
        {
            root_ = nullptr;
            map_page_ = nullptr;
            settings_page_ = nullptr;
            system_page_ = nullptr;

            speed_label_ = nullptr;
            attitude_label_ = nullptr;
            clock_label_ = nullptr;
            chrono_label_ = nullptr;
            fix_label_ = nullptr;
            mode_label_ = nullptr;
            altitude_label_ = nullptr;
            trip_label_ = nullptr;
            odo_label_ = nullptr;
            map_canvas_ = nullptr;
            settings_title_label_ = nullptr;
            settings_orientation_label_ = nullptr;
            settings_invert_label_ = nullptr;
            settings_threshold_label_ = nullptr;
            settings_hint_label_ = nullptr;
            system_title_label_ = nullptr;
            system_backend_label_ = nullptr;
            system_refresh_label_ = nullptr;
            system_flush_label_ = nullptr;
            system_heap_label_ = nullptr;
            system_action_label_ = nullptr;
            system_hint_label_ = nullptr;

            if (map_canvas_buffer_ != nullptr)
            {
                heap_caps_free(map_canvas_buffer_);
                map_canvas_buffer_ = nullptr;
            }
        }

        void deinitLvgl()
        {
            destroyUi();

            if (lv_disp_ != nullptr)
            {
                lv_disp_remove(lv_disp_);
                lv_disp_ = nullptr;
            }

            if (lv_draw_buf_1_ != nullptr)
            {
                heap_caps_free(lv_draw_buf_1_);
                lv_draw_buf_1_ = nullptr;
            }
            lv_draw_buf_pixels_ = 0;

            if (flush_mono_buffer_ != nullptr)
            {
                heap_caps_free(flush_mono_buffer_);
                flush_mono_buffer_ = nullptr;
            }
            flush_mono_capacity_ = 0;

            mono_frame_buffer_.deinit();

            if (lvgl_initialized_)
            {
                lv_deinit();
                lvgl_initialized_ = false;
            }
        }

        bool createUi()
        {
            lv_obj_t *top_panel;
            lv_obj_t *bottom_panel;
            const uint16_t content_width =
                display_width_ > (uint16_t)(kPagePadding * 2u)
                ? (uint16_t)(display_width_ - (uint16_t)(kPagePadding * 2u))
                : display_width_;
            const uint16_t top_panel_y = kPagePadding;
            const uint16_t map_top =
                (uint16_t)(top_panel_y + kTopPanelHeight + kMapTopGap);
            const uint16_t bottom_panel_y =
                display_height_ > (uint16_t)(kBottomPanelHeight + kBottomPanelBottomPadding)
                ? (uint16_t)(display_height_ - (uint16_t)(kBottomPanelHeight + kBottomPanelBottomPadding))
                : (uint16_t)(map_top + 1u);
            const uint16_t map_bottom =
                bottom_panel_y > kMapBottomGap
                ? (uint16_t)(bottom_panel_y - kMapBottomGap)
                : bottom_panel_y;

            map_canvas_x_ = kPagePadding;
            map_canvas_y_ = map_top;
            map_canvas_width_ = content_width > 0 ? content_width : 1;
            map_canvas_height_ = map_bottom > map_canvas_y_
                ? (uint16_t)(map_bottom - map_canvas_y_)
                : 1;
            map_canvas_margin_ = computeMapCanvasMargin(map_canvas_width_, map_canvas_height_);

            root_ = lv_scr_act();
            if (root_ == nullptr)
            {
                return false;
            }

            lv_obj_set_style_bg_color(root_, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(root_, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(root_, 0, 0);
            lv_obj_set_style_radius(root_, 0, 0);
            lv_obj_set_style_pad_all(root_, 0, 0);
            lv_obj_clear_flag(root_, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(root_, LV_SCROLLBAR_MODE_OFF);

            map_page_ = lv_obj_create(root_);
            lv_obj_set_size(map_page_, display_width_, display_height_);
            lv_obj_set_pos(map_page_, 0, 0);
            lv_obj_set_style_bg_color(map_page_, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(map_page_, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(map_page_, 0, 0);
            lv_obj_set_style_radius(map_page_, 0, 0);
            lv_obj_set_style_pad_all(map_page_, 0, 0);
            lv_obj_clear_flag(map_page_, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(map_page_, LV_SCROLLBAR_MODE_OFF);

            top_panel = lv_obj_create(map_page_);
            lv_obj_set_size(top_panel, content_width, kTopPanelHeight);
            lv_obj_set_pos(top_panel, kPagePadding, top_panel_y);
            lv_obj_set_style_bg_color(top_panel, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(top_panel, LV_OPA_COVER, 0);
            lv_obj_set_style_border_color(top_panel, lv_color_black(), 0);
            lv_obj_set_style_border_width(top_panel, 1, 0);
            lv_obj_set_style_radius(top_panel, 0, 0);
            lv_obj_set_style_pad_all(top_panel, 0, 0);
            lv_obj_clear_flag(top_panel, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(top_panel, LV_SCROLLBAR_MODE_OFF);

            speed_label_ = lv_label_create(top_panel);
            lv_label_set_text(speed_label_, "SPD  0.0 km/h");
            lv_obj_set_pos(speed_label_, 4, 4);
            lv_obj_set_style_text_color(speed_label_, lv_color_black(), 0);

            attitude_label_ = lv_label_create(top_panel);
            lv_label_set_text(attitude_label_, "R +0.0 P +0.0 Y +0.0");
            lv_obj_set_pos(attitude_label_, 4, 22);
            lv_obj_set_style_text_color(attitude_label_, lv_color_black(), 0);

            clock_label_ = lv_label_create(top_panel);
            lv_label_set_text(clock_label_, "--:--");
            lv_obj_align(clock_label_, LV_ALIGN_TOP_RIGHT, -4, 4);
            lv_obj_set_style_text_color(clock_label_, lv_color_black(), 0);

            chrono_label_ = lv_label_create(top_panel);
            lv_label_set_text(chrono_label_, "00:00");
            lv_obj_align(chrono_label_, LV_ALIGN_TOP_RIGHT, -4, 22);
            lv_obj_set_style_text_color(chrono_label_, lv_color_black(), 0);

            map_canvas_ = lv_canvas_create(map_page_);
            map_canvas_buffer_ = static_cast<lv_color_t *>(
                heap_caps_malloc((size_t)map_canvas_width_
                                 * (size_t)map_canvas_height_
                                 * sizeof(lv_color_t),
                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (map_canvas_buffer_ == nullptr)
            {
                map_canvas_buffer_ = static_cast<lv_color_t *>(
                    heap_caps_malloc((size_t)map_canvas_width_
                                     * (size_t)map_canvas_height_
                                     * sizeof(lv_color_t),
                                     MALLOC_CAP_8BIT));
            }

            if (map_canvas_buffer_ == nullptr)
            {
                PLATFORM_LOGE(kLvglProxyLogTag, "Failed to allocate map canvas buffer.");
                return false;
            }

            lv_canvas_set_buffer(map_canvas_,
                                 map_canvas_buffer_,
                                 map_canvas_width_,
                                 map_canvas_height_,
                                 LV_IMG_CF_TRUE_COLOR);
            lv_obj_set_pos(map_canvas_, map_canvas_x_, map_canvas_y_);
            lv_obj_set_style_border_color(map_canvas_, lv_color_black(), 0);
            lv_obj_set_style_border_width(map_canvas_, 1, 0);
            lv_obj_set_style_radius(map_canvas_, 0, 0);
            lv_obj_set_style_pad_all(map_canvas_, 0, 0);
            lv_canvas_fill_bg(map_canvas_, lv_color_white(), LV_OPA_COVER);

            bottom_panel = lv_obj_create(map_page_);
            lv_obj_set_size(bottom_panel, content_width, kBottomPanelHeight);
            lv_obj_set_pos(bottom_panel, kPagePadding, bottom_panel_y);
            lv_obj_set_style_bg_color(bottom_panel, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(bottom_panel, LV_OPA_COVER, 0);
            lv_obj_set_style_border_color(bottom_panel, lv_color_black(), 0);
            lv_obj_set_style_border_width(bottom_panel, 1, 0);
            lv_obj_set_style_radius(bottom_panel, 0, 0);
            lv_obj_set_style_pad_all(bottom_panel, 0, 0);
            lv_obj_clear_flag(bottom_panel, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(bottom_panel, LV_SCROLLBAR_MODE_OFF);

            fix_label_ = lv_label_create(bottom_panel);
            lv_label_set_text(fix_label_, "FIX:NOFIX");
            lv_obj_set_pos(fix_label_, 4, 2);

            mode_label_ = lv_label_create(bottom_panel);
            lv_label_set_text(mode_label_, "MODE: HDG");
            lv_obj_align(mode_label_, LV_ALIGN_TOP_MID, 0, 2);

            altitude_label_ = lv_label_create(bottom_panel);
            lv_label_set_text(altitude_label_, "ALT:0.0");
            lv_obj_align(altitude_label_, LV_ALIGN_TOP_RIGHT, -4, 2);

            trip_label_ = lv_label_create(bottom_panel);
            lv_label_set_text(trip_label_, "TRIP:0.00");
            lv_obj_set_pos(trip_label_, 4, 18);

            odo_label_ = lv_label_create(bottom_panel);
            lv_label_set_text(odo_label_, "ODO:0.00");
            lv_obj_align(odo_label_, LV_ALIGN_TOP_RIGHT, -4, 18);

            settings_page_ = lv_obj_create(root_);
            lv_obj_set_size(settings_page_, display_width_, display_height_);
            lv_obj_set_pos(settings_page_, 0, 0);
            lv_obj_set_style_bg_color(settings_page_, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(settings_page_, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(settings_page_, 0, 0);
            lv_obj_set_style_radius(settings_page_, 0, 0);
            lv_obj_set_style_pad_all(settings_page_, 0, 0);
            lv_obj_clear_flag(settings_page_, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(settings_page_, LV_SCROLLBAR_MODE_OFF);

            settings_title_label_ = lv_label_create(settings_page_);
            lv_label_set_text(settings_title_label_, "SETTINGS");
            lv_obj_set_pos(settings_title_label_, 10, 10);

            settings_orientation_label_ = lv_label_create(settings_page_);
            lv_label_set_text(settings_orientation_label_, "> ORI: HEADING_UP");
            lv_obj_set_pos(settings_orientation_label_, 10, 48);

            settings_invert_label_ = lv_label_create(settings_page_);
            lv_label_set_text(settings_invert_label_, "  INV: OFF");
            lv_obj_set_pos(settings_invert_label_, 10, 78);

            settings_threshold_label_ = lv_label_create(settings_page_);
            lv_label_set_text(settings_threshold_label_, "  THR: 128");
            lv_obj_set_pos(settings_threshold_label_, 10, 108);

            settings_hint_label_ = lv_label_create(settings_page_);
            lv_label_set_text(settings_hint_label_,
                              "K0:PAGE  K1:ITEM\nK3:S-CHANGE L-NEXT");
            lv_obj_set_pos(settings_hint_label_, 10, 160);

            system_page_ = lv_obj_create(root_);
            lv_obj_set_size(system_page_, display_width_, display_height_);
            lv_obj_set_pos(system_page_, 0, 0);
            lv_obj_set_style_bg_color(system_page_, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(system_page_, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(system_page_, 0, 0);
            lv_obj_set_style_radius(system_page_, 0, 0);
            lv_obj_set_style_pad_all(system_page_, 0, 0);
            lv_obj_clear_flag(system_page_, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(system_page_, LV_SCROLLBAR_MODE_OFF);

            system_title_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_title_label_, "SYSTEM");
            lv_obj_set_pos(system_title_label_, 10, 10);

            system_backend_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_backend_label_, "BACKEND: MONO_API");
            lv_obj_set_pos(system_backend_label_, 10, 44);

            system_refresh_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_refresh_label_, "REF R:FULL L:-- P:AUTO");
            lv_obj_set_pos(system_refresh_label_, 10, 72);

            system_flush_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_flush_label_, "FL S:0 C:0 Z:0 E:0");
            lv_obj_set_pos(system_flush_label_, 10, 100);

            system_heap_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_heap_label_, "HEAP:0K TRK:0 A:0x0");
            lv_obj_set_pos(system_heap_label_, 10, 128);

            system_action_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_action_label_, ">FULL  RST  POL:AUTO");
            lv_obj_set_pos(system_action_label_, 10, 156);

            system_hint_label_ = lv_label_create(system_page_);
            lv_label_set_text(system_hint_label_,
                              "K0:PAGE K1:ITEM\nK3:S-DO L-ALT");
            lv_obj_set_pos(system_hint_label_, 10, 186);

            lv_obj_add_flag(settings_page_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(system_page_, LV_OBJ_FLAG_HIDDEN);
            return true;
        }

        void updatePageVisibility()
        {
            if (router_.currentPage() == UIPage::MAP)
            {
                if (map_page_ != nullptr)
                {
                    lv_obj_clear_flag(map_page_, LV_OBJ_FLAG_HIDDEN);
                }
                if (settings_page_ != nullptr)
                {
                    lv_obj_add_flag(settings_page_, LV_OBJ_FLAG_HIDDEN);
                }
                if (system_page_ != nullptr)
                {
                    lv_obj_add_flag(system_page_, LV_OBJ_FLAG_HIDDEN);
                }
                return;
            }

            if (router_.currentPage() == UIPage::SETTINGS)
            {
                if (map_page_ != nullptr)
                {
                    lv_obj_add_flag(map_page_, LV_OBJ_FLAG_HIDDEN);
                }
                if (settings_page_ != nullptr)
                {
                    lv_obj_clear_flag(settings_page_, LV_OBJ_FLAG_HIDDEN);
                }
                if (system_page_ != nullptr)
                {
                    lv_obj_add_flag(system_page_, LV_OBJ_FLAG_HIDDEN);
                }
                return;
            }

            if (map_page_ != nullptr)
            {
                lv_obj_add_flag(map_page_, LV_OBJ_FLAG_HIDDEN);
            }
            if (settings_page_ != nullptr)
            {
                lv_obj_add_flag(settings_page_, LV_OBJ_FLAG_HIDDEN);
            }
            if (system_page_ != nullptr)
            {
                lv_obj_clear_flag(system_page_, LV_OBJ_FLAG_HIDDEN);
            }
        }

        void updateHud(const UISnapshot &snapshot,
                       const MapMode mode)
        {
            char chrono_text[16] = {0};

            if (speed_label_ != nullptr)
            {
                lv_label_set_text_fmt(speed_label_,
                                      "SPD %5.1f km/h",
                                      snapshot.speed_kph);
            }

            if (attitude_label_ != nullptr)
            {
                lv_label_set_text_fmt(attitude_label_,
                                      "R %+.1f P %+.1f Y %+.1f",
                                      snapshot.roll_deg,
                                      snapshot.pitch_deg,
                                      snapshot.heading_deg);
            }

            if (clock_label_ != nullptr)
            {
                if (snapshot.clock_valid)
                {
                    lv_label_set_text_fmt(clock_label_,
                                          "%02u:%02u",
                                          (unsigned int)snapshot.local_hour,
                                          (unsigned int)snapshot.local_minute);
                }
                else
                {
                    lv_label_set_text(clock_label_, "--:--");
                }
            }

            if (chrono_label_ != nullptr)
            {
                formatChronoText(snapshot.elapsed_seconds,
                                 chrono_text,
                                 sizeof(chrono_text));
                lv_label_set_text(chrono_label_, chrono_text);
            }

            if (fix_label_ != nullptr)
            {
                if (snapshot.hdop_valid)
                {
                    lv_label_set_text_fmt(fix_label_,
                                          "FIX:%s HDP:%.1f",
                                          fixTypeToText(snapshot.fix_type),
                                          snapshot.hdop);
                }
                else
                {
                    lv_label_set_text_fmt(fix_label_,
                                          "FIX:%s HDP:--",
                                          fixTypeToText(snapshot.fix_type));
                }
            }

            if (mode_label_ != nullptr)
            {
                lv_label_set_text_fmt(mode_label_,
                                      "%s %s",
                                      mapModeToText(mode),
                                      snapshot.moving ? "MOV" : "STOP");
            }

            if (altitude_label_ != nullptr)
            {
                lv_label_set_text_fmt(altitude_label_,
                                      "ALT:%.1fm T:%.1f",
                                      snapshot.altitude_m,
                                      snapshot.temperature_c);
            }

            if (trip_label_ != nullptr)
            {
                if (snapshot.ride_metrics_valid)
                {
                    lv_label_set_text_fmt(trip_label_,
                                          "TRIP:%.2f",
                                          snapshot.trip_km);
                }
                else
                {
                    lv_label_set_text(trip_label_, "TRIP:--");
                }
            }

            if (odo_label_ != nullptr)
            {
                if (snapshot.ride_metrics_valid)
                {
                    lv_label_set_text_fmt(odo_label_,
                                          "ODO:%.1f",
                                          snapshot.odometer_km);
                }
                else
                {
                    lv_label_set_text(odo_label_, "ODO:--");
                }
            }
        }

        void updateSettingsPage(const UISnapshot &snapshot)
        {
            const SettingsItem active_item = router_.currentSettingsItem();
            const char *orientation_prefix = active_item == SettingsItem::ORIENTATION ? ">" : " ";
            const char *invert_prefix = active_item == SettingsItem::INVERT ? ">" : " ";
            const char *threshold_prefix = active_item == SettingsItem::THRESHOLD ? ">" : " ";

            if (settings_orientation_label_ != nullptr)
            {
                lv_label_set_text_fmt(settings_orientation_label_,
                                      "%s ORI: %s",
                                      orientation_prefix,
                                      orientationModeToText(snapshot.settings.orientation_mode));
            }

            if (settings_invert_label_ != nullptr)
            {
                lv_label_set_text_fmt(settings_invert_label_,
                                      "%s INV: %s",
                                      invert_prefix,
                                      snapshot.settings.invert_colors ? "ON" : "OFF");
            }

            if (settings_threshold_label_ != nullptr)
            {
                lv_label_set_text_fmt(settings_threshold_label_,
                                      "%s THR: %u",
                                      threshold_prefix,
                                      (unsigned int)snapshot.settings.mono_threshold);
            }
        }

        void updateSystemPage(const UISnapshot &snapshot,
                              const MapMode mode)
        {
            (void)mode;

            const uint32_t free_heap_kb =
                (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_8BIT) / 1024u);
            const char *pending_refresh_text =
                force_full_refresh_.load(std::memory_order_relaxed) ? "FULL" : "PART";
            const char *last_refresh_text =
                last_commit_valid_ ? refreshModeToText(last_commit_mode_) : "--";
            const char *policy_text = refreshPolicyToText(refresh_policy_);
            const SystemItem active_item = router_.currentSystemItem();
            const char *full_prefix = active_item == SystemItem::FORCE_FULL ? ">" : " ";
            const char *reset_prefix = active_item == SystemItem::RESET_STATS ? ">" : " ";
            const char *policy_prefix = active_item == SystemItem::REFRESH_POLICY ? ">" : " ";

            if (system_backend_label_ != nullptr)
            {
                lv_label_set_text(system_backend_label_, "BACKEND: MONO_API/ST7789");
            }

            if (system_refresh_label_ != nullptr)
            {
                lv_label_set_text_fmt(system_refresh_label_,
                                      "REF R:%s L:%s P:%s",
                                      pending_refresh_text,
                                      last_refresh_text,
                                      policy_text);
            }

            if (system_flush_label_ != nullptr)
            {
                lv_label_set_text_fmt(system_flush_label_,
                                      "FL S:%u C:%u Z:%u E:%u",
                                      (unsigned int)flush_submit_count_,
                                      (unsigned int)flush_commit_count_,
                                      (unsigned int)flush_nochange_count_,
                                      (unsigned int)flush_error_count_);
            }

            if (system_heap_label_ != nullptr)
            {
                lv_label_set_text_fmt(system_heap_label_,
                                      "HEAP:%uK TRK:%u A:%ux%u",
                                      (unsigned int)free_heap_kb,
                                      (unsigned int)snapshot.track_points.size(),
                                      (unsigned int)last_flush_width_,
                                      (unsigned int)last_flush_height_);
            }

            if (system_action_label_ != nullptr)
            {
                lv_label_set_text_fmt(system_action_label_,
                                      "%sFULL  %sRST  %sPOL:%s",
                                      full_prefix,
                                      reset_prefix,
                                      policy_prefix,
                                      policy_text);
            }
        }

        #include "lvgl_proxy_map.inc"


        void renderLoop()
        {
            auto last_tick_tp = std::chrono::steady_clock::now();

            while (!stop_flag_.load(std::memory_order_acquire))
            {
                const auto now_tp = std::chrono::steady_clock::now();
                const auto tick_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(now_tp - last_tick_tp);

                if (tick_ms.count() > 0)
                {
                    lv_tick_inc(static_cast<uint32_t>(tick_ms.count()));
                    last_tick_tp = now_tp;
                }

                drainPendingInputEvents();

                UISnapshot snapshot = store_.buildSnapshot();
                map_mode_controller_.update(snapshot);
                const MapMode map_mode = map_mode_controller_.mode();

                mono_threshold_.store(snapshot.settings.mono_threshold,
                                      std::memory_order_relaxed);
                mono_invert_.store(snapshot.settings.invert_colors,
                                   std::memory_order_relaxed);

                if (page_dirty_)
                {
                    updatePageVisibility();
                    page_dirty_ = false;
                }

                if (router_.currentPage() == UIPage::MAP)
                {
                    const bool map_track_dirty = store_.consumeTrackDirty();
                    const bool map_interval_reached =
                        (now_tp - last_map_refresh_tp_) >= kMapRefreshInterval;

                    updateHud(snapshot, map_mode);

                    if (map_track_dirty || map_interval_reached)
                    {
                        renderMapCanvas(snapshot, map_mode);
                        last_map_refresh_tp_ = now_tp;
                    }
                }

                if (router_.currentPage() == UIPage::SETTINGS || settings_dirty_)
                {
                    updateSettingsPage(snapshot);
                    settings_dirty_ = false;
                }

                if (router_.currentPage() == UIPage::SYSTEM || system_dirty_)
                {
                    updateSystemPage(snapshot, map_mode);
                    system_dirty_ = false;
                }

                (void)lv_timer_handler();
                waitForPendingInputOrTimeout();
            }
        }

    private:
        std::thread render_thread_;
        std::thread input_thread_;
        std::atomic_bool stop_flag_;
        std::atomic_bool running_;

        std::mutex pending_input_mutex_;
        std::condition_variable pending_input_cv_;
        std::deque<InputKeyEvent> pending_input_events_;

        UIStore store_;
        UIRouter router_;
        MapModeController map_mode_controller_;

        bool lvgl_initialized_;
        lv_disp_t *lv_disp_;
        lv_disp_draw_buf_t lv_draw_buf_;
        lv_disp_drv_t lv_disp_drv_;
        lv_color_t *lv_draw_buf_1_;
        uint32_t lv_draw_buf_pixels_;
        uint16_t display_width_;
        uint16_t display_height_;

        MonoFrameBuffer mono_frame_buffer_;
        uint8_t *flush_mono_buffer_;
        uint32_t flush_mono_capacity_;
        bool flush_error_logged_;
        bool input_ready_;

        std::atomic_uint32_t mono_threshold_;
        std::atomic_bool mono_invert_;
        std::atomic_bool force_full_refresh_;
        RefreshPolicy refresh_policy_;

        uint32_t flush_submit_count_;
        uint32_t flush_commit_count_;
        uint32_t flush_nochange_count_;
        uint32_t flush_full_commit_count_;
        uint32_t flush_partial_commit_count_;
        uint32_t flush_error_count_;
        uint16_t last_flush_width_;
        uint16_t last_flush_height_;
        enum DisplayRefreshMode last_commit_mode_;
        bool last_commit_valid_;

        lv_obj_t *root_;
        lv_obj_t *map_page_;
        lv_obj_t *settings_page_;
        lv_obj_t *system_page_;

        lv_obj_t *speed_label_;
        lv_obj_t *attitude_label_;
        lv_obj_t *clock_label_;
        lv_obj_t *chrono_label_;
        lv_obj_t *fix_label_;
        lv_obj_t *mode_label_;
        lv_obj_t *altitude_label_;
        lv_obj_t *trip_label_;
        lv_obj_t *odo_label_;

        lv_obj_t *map_canvas_;
        lv_color_t *map_canvas_buffer_;
        uint16_t map_canvas_x_;
        uint16_t map_canvas_y_;
        uint16_t map_canvas_width_;
        uint16_t map_canvas_height_;
        uint16_t map_canvas_margin_;

        lv_obj_t *settings_title_label_;
        lv_obj_t *settings_orientation_label_;
        lv_obj_t *settings_invert_label_;
        lv_obj_t *settings_threshold_label_;
        lv_obj_t *settings_hint_label_;

        lv_obj_t *system_title_label_;
        lv_obj_t *system_backend_label_;
        lv_obj_t *system_refresh_label_;
        lv_obj_t *system_flush_label_;
        lv_obj_t *system_heap_label_;
        lv_obj_t *system_action_label_;
        lv_obj_t *system_hint_label_;

        bool page_dirty_;
        bool settings_dirty_;
        bool system_dirty_;
        std::chrono::steady_clock::time_point last_map_refresh_tp_;
};

LvglProxy::LvglProxy()
    : impl_(new Impl())
{
}

LvglProxy::~LvglProxy()
{
    delete impl_;
    impl_ = nullptr;
}

bool LvglProxy::start()
{
    return impl_ ? impl_->start() : false;
}

void LvglProxy::stop()
{
    if (impl_)
    {
        impl_->stop();
    }
}

bool LvglProxy::isRunning() const
{
    return impl_ ? impl_->isRunning() : false;
}

void LvglProxy::onNavigationState(const Navigation::NavigationState &data)
{
    if (impl_)
    {
        impl_->onNavigationState(data);
    }
}

void LvglProxy::onRideMetrics(const Ride::RideMetrics &data)
{
    if (impl_)
    {
        impl_->onRideMetrics(data);
    }
}
}  // namespace Hmi
