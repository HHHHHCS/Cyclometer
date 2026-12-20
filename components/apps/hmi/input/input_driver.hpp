#pragma once

#include "ui/ui_types.hpp"

namespace Hmi
{
/* HMI 内唯一直接访问 input_dev_* 的类。
 *
 * read() 每次从设备队列取出一个语义按键事件并转换为 Ui::InputEvent。
 * 没有事件、设备未就绪或返回错误时返回 false；设备缺失不会阻止渲染。 */
class InputDriver final
{
    public:
        InputDriver() = default;
        ~InputDriver();

        InputDriver(const InputDriver &) = delete;
        InputDriver &operator=(const InputDriver &) = delete;
        InputDriver(InputDriver &&) = delete;
        InputDriver &operator=(InputDriver &&) = delete;

        /* best-effort：失败只记录警告并返回 false。 */
        bool initialize();
        void shutdown();

        bool isInitialized() const
        {
            return initialized_;
        }

        bool read(Ui::InputEvent &event);

    private:
        bool initialized_ = false;
};
}  // namespace Hmi
