#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "ui/ui_types.hpp"

namespace Hmi
{
class ScreenDriver;
class InputDriver;

struct UiRunResult
{
        bool ok = false;
        bool input_activity = false;
        uint8_t brightness_percent = 100;
        bool auto_dim_enabled = false;
};

/* HMI 的 UI 适配层与 Ui::Platform 实现。
 *
 * 拥有唯一的 Ui::View（Ui::LvglUi），不创建线程。monitor 只调用
 * start()/stop()/run()；run() 每次最多消费 8 个按键事件、把 UI 返回的
 * Command 应用到内部 Store，再用最新 Store 构建 Model 并调用 view.update()。
 * 导航/骑行服务订阅、计时器、设置和地图 overlay 映射都封装在 proxy 内部。 */
class UiProxy final : public Ui::Platform
{
    public:
        UiProxy();
        ~UiProxy() override;

        UiProxy(const UiProxy &) = delete;
        UiProxy &operator=(const UiProxy &) = delete;
        UiProxy(UiProxy &&) = delete;
        UiProxy &operator=(UiProxy &&) = delete;

        bool start(ScreenDriver &screen,
                   InputDriver &input,
                   uint16_t width,
                   uint16_t height);
        void stop();
        bool isRunning() const;
        UiRunResult run();

        /* Ui::Platform */
        bool present(const Ui::Rect &area,
                     const uint16_t *rgb565_pixels) override;
        void *allocateBuffer(size_t bytes) override;
        void freeBuffer(void *ptr) override;
        Ui::MapOverlay fetchMapOverlay(const Ui::MapOverlayRequest &request) override;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Hmi
