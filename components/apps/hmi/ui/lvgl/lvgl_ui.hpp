#pragma once

#include <memory>

#include "../ui_types.hpp"

namespace Hmi::Ui
{
/**
 * LVGL 8.4 implementation of the full-colour 320x240 cycling computer HMI.
 *
 * The header deliberately hides every LVGL type; callers only use the Ui::View
 * contract.  All LVGL, PSRAM and drawing details live in lvgl_ui.cpp.
 */
class LvglUi final : public View
{
public:
    LvglUi();
    ~LvglUi() override;

    LvglUi(const LvglUi &) = delete;
    LvglUi &operator=(const LvglUi &) = delete;
    LvglUi(LvglUi &&) = delete;
    LvglUi &operator=(LvglUi &&) = delete;

    bool initialize(Platform &platform, uint16_t width, uint16_t height) override;
    void update(const Model &model) override;
    std::optional<Command> handleInput(const InputEvent &event) override;
    void shutdown() override;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace Hmi::Ui
