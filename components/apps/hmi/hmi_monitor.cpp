#include "hmi/hmi_monitor.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>

#include "esp_err.h"
#include "esp_pthread.h"

#include "backlight/backlight_manager.hpp"
#include "input/input_driver.hpp"
#include "screen/screen_driver.hpp"
#include "ui_proxy/ui_proxy.hpp"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kHmiMonitorLogTag[] = "hmi_monitor";
constexpr uint32_t kSchedulerPeriodMs = 20;
constexpr size_t kSchedulerStackSize = 24576;
constexpr const char *kSchedulerThreadName = "hmi_monitor";
constexpr int64_t kRunFailureLogIntervalMs = 5000;

uint64_t steadyNowMs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}
}  // namespace

namespace Hmi
{
/* 生命周期与调度所有者。
 *
 * 启动顺序：屏幕 -> 背光(输出 0) -> 输入(best-effort) -> 清屏 -> UI proxy
 * -> 配置唯一的调度线程 -> 启动线程。调度线程每 20ms 只调用
 * ui_proxy_->run()，并把运行结果交给背光策略；hmi_monitor 不直接访问
 * LVGL/View，也不转发导航或骑行数据（订阅在 proxy 内部完成）。 */
class HmiMonitor::Impl
{
    public:
        Impl()
            : screen_()
            , input_()
            , backlight_(screen_)
            , ui_proxy_()
            , worker_()
            , worker_mutex_()
            , worker_cv_()
            , stop_requested_(false)
            , running_(false)
            , first_frame_activated_(false)
            , last_run_failure_log_ms_(-1)
        {
            if (!start())
            {
                PLATFORM_LOGE(kHmiMonitorLogTag,
                              "HMI monitor failed to start; continuing without HMI.");
            }
        }

        ~Impl()
        {
            stop();
        }

        bool isRunning() const
        {
            return running_.load(std::memory_order_acquire);
        }

    private:
        bool start()
        {
            if (running_.load(std::memory_order_acquire) || worker_.joinable())
            {
                return running_.load(std::memory_order_acquire);
            }

            if (!screen_.initialize())
            {
                PLATFORM_LOGE(kHmiMonitorLogTag, "Screen driver initialization failed.");
                rollbackStartup();
                return false;
            }

            if (!backlight_.initialize())
            {
                PLATFORM_LOGE(kHmiMonitorLogTag, "Backlight initialization failed.");
                rollbackStartup();
                return false;
            }

            /* 输入设备缺失/失败不影响彩色 UI 渲染，只是没有按键控制。 */
            if (!input_.initialize())
            {
                PLATFORM_LOGW(kHmiMonitorLogTag,
                              "Key input unavailable; rendering without key control and auto-dim disabled.");
            }

            if (!screen_.clear())
            {
                PLATFORM_LOGE(kHmiMonitorLogTag, "Initial screen clear failed.");
                rollbackStartup();
                return false;
            }

            if (!ui_proxy_.start(screen_, input_, screen_.width(), screen_.height()))
            {
                PLATFORM_LOGE(kHmiMonitorLogTag, "UI proxy start failed.");
                rollbackStartup();
                return false;
            }

            esp_pthread_cfg_t pthread_cfg = esp_pthread_get_default_config();
            pthread_cfg.stack_size = kSchedulerStackSize;
            pthread_cfg.thread_name = kSchedulerThreadName;
            pthread_cfg.inherit_cfg = false;
            if (esp_pthread_set_cfg(&pthread_cfg) != ESP_OK)
            {
                PLATFORM_LOGE(kHmiMonitorLogTag,
                              "Failed to configure HMI scheduler pthread (stack=%u).",
                              static_cast<unsigned int>(kSchedulerStackSize));
                rollbackStartup();
                return false;
            }

            {
                std::lock_guard<std::mutex> lock(worker_mutex_);
                stop_requested_ = false;
            }
            first_frame_activated_ = false;
            last_run_failure_log_ms_ = -1;

            running_.store(true, std::memory_order_release);
            worker_ = std::thread(&Impl::schedulerLoop, this);

            PLATFORM_LOGI(kHmiMonitorLogTag,
                          "HMI started: screen=%ux%u RGB565 scheduler_period=%u ms stack=%u.",
                          static_cast<unsigned int>(screen_.width()),
                          static_cast<unsigned int>(screen_.height()),
                          static_cast<unsigned int>(kSchedulerPeriodMs),
                          static_cast<unsigned int>(kSchedulerStackSize));
            return true;
        }

        /* 失败回滚与正常停止使用同一顺序：
         * 线程 -> proxy.stop -> input.shutdown -> backlight.shutdown -> screen.shutdown */
        void rollbackStartup()
        {
            running_.store(false, std::memory_order_release);
            ui_proxy_.stop();
            input_.shutdown();
            backlight_.shutdown();
            screen_.shutdown();
        }

        void stop()
        {
            const bool was_running = running_.load(std::memory_order_acquire);
            bool has_worker = false;

            {
                std::lock_guard<std::mutex> lock(worker_mutex_);
                stop_requested_ = true;
                has_worker = worker_.joinable();
            }
            worker_cv_.notify_all();
            running_.store(false, std::memory_order_release);
            if (worker_.joinable())
            {
                worker_.join();
            }

            const bool had_resources = was_running || has_worker
                || ui_proxy_.isRunning() || input_.isInitialized()
                || backlight_.isInitialized() || screen_.isInitialized();

            rollbackStartup();

            {
                std::lock_guard<std::mutex> lock(worker_mutex_);
                stop_requested_ = false;
            }
            first_frame_activated_ = false;
            last_run_failure_log_ms_ = -1;

            if (had_resources)
            {
                PLATFORM_LOGI(kHmiMonitorLogTag, "HMI stopped.");
            }
        }

        void schedulerLoop()
        {
            std::unique_lock<std::mutex> lock(worker_mutex_);
            while (!stop_requested_)
            {
                lock.unlock();

                const UiRunResult result = ui_proxy_.run();
                const uint64_t now_ms = steadyNowMs();

                if (result.ok)
                {
                    last_run_failure_log_ms_ = -1;
                    if (!first_frame_activated_)
                    {
                        first_frame_activated_ = true;
                        backlight_.activate(now_ms);
                    }
                    backlight_.setUserBrightness(result.brightness_percent);
                    /* Without a usable key input there is no way to restore a
                     * dimmed screen, so never auto-dim in that case. */
                    const bool effective_auto_dim =
                        result.auto_dim_enabled && input_.isInitialized();
                    backlight_.setAutoDim(effective_auto_dim, now_ms);
                    if (result.input_activity)
                    {
                        backlight_.noteUserActivity(now_ms);
                    }
                    backlight_.tick(now_ms);
                }
                else
                {
                    logRunFailure(now_ms);
                }

                lock.lock();
                if (stop_requested_)
                {
                    break;
                }
                worker_cv_.wait_for(lock,
                                    std::chrono::milliseconds(kSchedulerPeriodMs),
                                    [this] { return stop_requested_; });
            }
        }

        void logRunFailure(const uint64_t now_ms)
        {
            if (last_run_failure_log_ms_ >= 0
                && now_ms >= static_cast<uint64_t>(last_run_failure_log_ms_)
                && now_ms - static_cast<uint64_t>(last_run_failure_log_ms_)
                    < static_cast<uint64_t>(kRunFailureLogIntervalMs))
            {
                return;
            }
            last_run_failure_log_ms_ = static_cast<int64_t>(now_ms);
            PLATFORM_LOGW(kHmiMonitorLogTag,
                          "UI run failed (throttled); retrying every %u ms.",
                          static_cast<unsigned int>(kSchedulerPeriodMs));
        }

        ScreenDriver screen_;
        InputDriver input_;
        BacklightManager backlight_;
        UiProxy ui_proxy_;
        std::thread worker_;
        std::mutex worker_mutex_;
        std::condition_variable worker_cv_;
        bool stop_requested_;
        std::atomic<bool> running_;
        bool first_frame_activated_;
        int64_t last_run_failure_log_ms_;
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
