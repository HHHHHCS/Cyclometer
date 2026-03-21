#pragma once

#include <memory>

namespace Hmi
{
class HmiMonitor
{
    public:
        HmiMonitor();
        ~HmiMonitor();

        HmiMonitor(const HmiMonitor &) = delete;
        HmiMonitor &operator=(const HmiMonitor &) = delete;
        HmiMonitor(HmiMonitor &&) = delete;
        HmiMonitor &operator=(HmiMonitor &&) = delete;

        static HmiMonitor& instance();

        bool isRunning() const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Hmi
