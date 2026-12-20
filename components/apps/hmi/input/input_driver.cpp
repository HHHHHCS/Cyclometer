#include "input/input_driver.hpp"

#include <cstdint>

#include "input.h"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kInputLogTag[] = "hmi_input";

bool mapKey(const InputKeyID key_id, Hmi::Ui::Key &key)
{
    switch (key_id)
    {
        case INPUT_KEY_0:
            key = Hmi::Ui::Key::Key0;
            return true;
        case INPUT_KEY_1:
            key = Hmi::Ui::Key::Key1;
            return true;
        case INPUT_KEY_2:
            key = Hmi::Ui::Key::Key2;
            return true;
        case INPUT_KEY_3:
            key = Hmi::Ui::Key::Key3;
            return true;
        case INPUT_KEY_4:
            key = Hmi::Ui::Key::Key4;
            return true;
        case INPUT_KEY_5:
            key = Hmi::Ui::Key::Key5;
            return true;
        case INPUT_KEY_NONE:
        default:
            return false;
    }
}

bool mapEventType(const InputKeyEventType event_type, Hmi::Ui::KeyEventType &type)
{
    switch (event_type)
    {
        case INPUT_KEY_EVENT_PRESS:
            type = Hmi::Ui::KeyEventType::Press;
            return true;
        case INPUT_KEY_EVENT_SHORT_PRESS:
            type = Hmi::Ui::KeyEventType::ShortPress;
            return true;
        case INPUT_KEY_EVENT_LONG_PRESS:
            type = Hmi::Ui::KeyEventType::LongPress;
            return true;
        case INPUT_KEY_EVENT_NONE:
        default:
            return false;
    }
}
}  // namespace

namespace Hmi
{
InputDriver::~InputDriver()
{
    shutdown();
}

bool InputDriver::initialize()
{
    if (initialized_)
    {
        return true;
    }

    if (input_dev_init(INPUT_DEV_0) != 0)
    {
        PLATFORM_LOGW(kInputLogTag,
                      "input_dev_init failed; continuing without key input.");
        return false;
    }

    initialized_ = true;
    PLATFORM_LOGI(kInputLogTag, "Key input ready.");
    return true;
}

void InputDriver::shutdown()
{
    if (!initialized_)
    {
        return;
    }

    input_dev_deinit(INPUT_DEV_0);
    initialized_ = false;
    PLATFORM_LOGI(kInputLogTag, "Key input released.");
}

bool InputDriver::read(Ui::InputEvent &event)
{
    event = Ui::InputEvent{};
    if (!initialized_)
    {
        return false;
    }

    InputKeyEvent raw = {};
    if (input_dev_read_key_event(INPUT_DEV_0, &raw) != 0)
    {
        return false;
    }

    Ui::Key key = Ui::Key::None;
    Ui::KeyEventType type = Ui::KeyEventType::None;
    if (!mapKey(raw.key_id, key) || !mapEventType(raw.event_type, type))
    {
        return false;
    }

    event.key = key;
    event.type = type;
    event.duration_ms = raw.duration_ms;
    return true;
}
}  // namespace Hmi
