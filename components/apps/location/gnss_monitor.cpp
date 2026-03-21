#include "location/gnss_monitor.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "sensors.h"

#include "data_publisher/data_publisher.hpp"
#include "gnss_data_parser.h"
#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kGnssMonitorLogTag[] = "gnss_mon";
constexpr auto kReaderIdleSleep = std::chrono::milliseconds(2);
constexpr size_t kRawBufferMaxBytes = 2048;
}

namespace Location
{
class GNSSMonitor::Impl
{
    public:
        using DataSubscriber = GNSSMonitor::DataSubscriber;
        using SubscriptionId = GNSSMonitor::SubscriptionId;

        Impl()
            : devices_()
            , data_publisher_(std::make_unique<Publisher<GNSSData>>())
            , ready_(false)
        {
            ready_.store(createNewDevice(GNSS_DEV_0), std::memory_order_release);
        }

        ~Impl()
        {
            clearAllDevices();
        }

        SubscriptionId subscribe(DataSubscriber subscriber)
        {
            if (!data_publisher_)
            {
                return GNSSMonitor::kInvalidSubscriptionId;
            }

            return data_publisher_->subscribe(std::move(subscriber));
        }

        bool unsubscribe(const SubscriptionId subscription_id)
        {
            if (!data_publisher_)
            {
                return false;
            }

            return data_publisher_->unsubscribe(subscription_id);
        }

        bool isReady() const
        {
            return ready_.load(std::memory_order_acquire);
        }

    private:
        class GNSSDevWorker
        {
            public:
                using DataCallback = std::function<void(const GNSSData&)>;

                GNSSDevWorker(const uint8_t id, DataCallback data_callback)
                    : id_(id)
                    , reader_thread_()
                    , parser_thread_()
                    , stop_flag_(true)
                    , running_(false)
                    , initialized_(false)
                    , raw_nmea_()
                    , raw_nmea_mutex_()
                    , parse_condition_()
                    , data_parser_()
                    , data_callback_(std::move(data_callback))
                {
                    if (gnss_dev_init(static_cast<GNSSDevID>(id_)) != 0)
                    {
                        PLATFORM_LOGE(kGnssMonitorLogTag,
                                      "Failed to initialize GNSS device %u.",
                                      id_);
                        return;
                    }

                    data_parser_ = std::make_unique<NMEAParser>();
                    if (!data_parser_)
                    {
                        PLATFORM_LOGE(kGnssMonitorLogTag, "Failed to initialize NMEA parser.");
                        gnss_dev_deinit(static_cast<GNSSDevID>(id_));
                        return;
                    }

                    initialized_ = true;
                }

                ~GNSSDevWorker()
                {
                    stop();
                    if (initialized_)
                    {
                        gnss_dev_deinit(static_cast<GNSSDevID>(id_));
                        initialized_ = false;
                    }
                }

                bool start()
                {
                    if (!initialized_)
                    {
                        return false;
                    }

                    if (running_.load(std::memory_order_acquire))
                    {
                        return true;
                    }

                    {
                        std::lock_guard<std::mutex> lock(raw_nmea_mutex_);
                        raw_nmea_.clear();
                    }

                    stop_flag_.store(false, std::memory_order_release);
                    reader_thread_ = std::thread(&GNSSDevWorker::readerLoop, this);
                    parser_thread_ = std::thread(&GNSSDevWorker::parserLoop, this);
                    running_.store(true, std::memory_order_release);
                    PLATFORM_LOGI(kGnssMonitorLogTag, "GNSS worker %u started.", id_);
                    return true;
                }

                void stop()
                {
                    if (!running_.load(std::memory_order_acquire)
                        && !reader_thread_.joinable()
                        && !parser_thread_.joinable())
                    {
                        return;
                    }

                    stop_flag_.store(true, std::memory_order_release);
                    parse_condition_.notify_all();

                    if (reader_thread_.joinable())
                    {
                        reader_thread_.join();
                    }

                    if (parser_thread_.joinable())
                    {
                        parser_thread_.join();
                    }

                    running_.store(false, std::memory_order_release);
                    PLATFORM_LOGI(kGnssMonitorLogTag, "GNSS worker %u stopped.", id_);
                }

                bool isInitialized() const
                {
                    return initialized_;
                }

                uint8_t id() const
                {
                    return id_;
                }

            private:
                bool hasCompleteSentenceLocked() const
                {
                    const size_t start_pos = raw_nmea_.find('$');
                    if (start_pos == std::string::npos)
                    {
                        return false;
                    }

                    return raw_nmea_.find('\n', start_pos) != std::string::npos;
                }

                std::optional<std::string> popSentenceLocked()
                {
                    const size_t start_pos = raw_nmea_.find('$');
                    if (start_pos == std::string::npos)
                    {
                        raw_nmea_.clear();
                        return std::nullopt;
                    }

                    if (start_pos > 0)
                    {
                        raw_nmea_.erase(0, start_pos);
                    }

                    const size_t end_pos = raw_nmea_.find('\n');
                    if (end_pos == std::string::npos)
                    {
                        return std::nullopt;
                    }

                    std::string sentence = raw_nmea_.substr(0, end_pos + 1);
                    raw_nmea_.erase(0, end_pos + 1);
                    return sentence;
                }

                void readerLoop()
                {
                    while (!stop_flag_.load(std::memory_order_acquire))
                    {
                        char one_char = '\0';
                        const int read_size = gnss_dev_read_noblock(static_cast<GNSSDevID>(id_), &one_char, 1);
                        if (read_size <= 0)
                        {
                            std::this_thread::sleep_for(kReaderIdleSleep);
                            continue;
                        }

                        {
                            std::lock_guard<std::mutex> lock(raw_nmea_mutex_);
                            raw_nmea_.push_back(one_char);

                            if (raw_nmea_.size() > kRawBufferMaxBytes)
                            {
                                const size_t last_start_pos = raw_nmea_.rfind('$');
                                if (last_start_pos == std::string::npos)
                                {
                                    raw_nmea_.clear();
                                }
                                else if (last_start_pos > 0)
                                {
                                    raw_nmea_.erase(0, last_start_pos);
                                }
                            }
                        }

                        parse_condition_.notify_one();
                    }
                }

                void parserLoop()
                {
                    while (!stop_flag_.load(std::memory_order_acquire))
                    {
                        std::unique_lock<std::mutex> lock(raw_nmea_mutex_);
                        parse_condition_.wait(lock, [this]() {
                            return stop_flag_.load(std::memory_order_relaxed) || hasCompleteSentenceLocked();
                        });

                        if (stop_flag_.load(std::memory_order_acquire))
                        {
                            break;
                        }

                        std::optional<std::string> sentence = popSentenceLocked();
                        lock.unlock();

                        if (!sentence.has_value() || !data_parser_)
                        {
                            continue;
                        }

                        PLATFORM_LOGD(kGnssMonitorLogTag, "Parse NMEA: %s", sentence->c_str());
                        if (!data_parser_->parse(sentence.value()))
                        {
                            continue;
                        }

                        const std::optional<GNSSData> data = data_parser_->takeData();
                        if (!data.has_value() || !data_callback_)
                        {
                            continue;
                        }

                        data_callback_(data.value());
                        PLATFORM_LOGI(kGnssMonitorLogTag,
                                      "GNSS data ts[%lld] lat[%f] lon[%f] alt[%f] spd[%f] trk[%f]",
                                      static_cast<long long>(std::chrono::system_clock::to_time_t(data->timestamp)),
                                      data->latitude,
                                      data->longitude,
                                      data->altitude_m,
                                      data->speed_kph,
                                      data->true_track);
                    }
                }

            private:
                uint8_t id_;
                std::thread reader_thread_;
                std::thread parser_thread_;
                std::atomic_bool stop_flag_;
                std::atomic_bool running_;
                bool initialized_;

                std::string raw_nmea_;
                std::mutex raw_nmea_mutex_;
                std::condition_variable parse_condition_;

                std::unique_ptr<GNSSDataParser> data_parser_;
                DataCallback data_callback_;
        };

        bool createNewDevice(const uint8_t id)
        {
            for (const auto &device : devices_)
            {
                if (device && device->id() == id)
                {
                    return true;
                }
            }

            auto worker = std::make_unique<GNSSDevWorker>(id,
                                                          [this](const GNSSData &data) {
                                                              handleData(data);
                                                          });
            if (!worker || !worker->isInitialized() || !worker->start())
            {
                PLATFORM_LOGE(kGnssMonitorLogTag, "Failed to create GNSS worker for id %u.", id);
                return false;
            }

            devices_.emplace_back(std::move(worker));
            return true;
        }

        void clearAllDevices()
        {
            for (auto &device : devices_)
            {
                if (device)
                {
                    device->stop();
                }
            }

            devices_.clear();
            ready_.store(false, std::memory_order_release);
        }

        void handleData(const GNSSData& data)
        {
            if (data_publisher_)
            {
                data_publisher_->publish(data);
            }
        }

    private:
        std::list<std::unique_ptr<GNSSDevWorker>> devices_;
        std::unique_ptr<Publisher<GNSSData>> data_publisher_;
        std::atomic_bool ready_;
};

GNSSMonitor::GNSSMonitor()
    : impl_(std::make_unique<Impl>())
{
}

GNSSMonitor::~GNSSMonitor() = default;

GNSSMonitor& GNSSMonitor::instance()
{
    static GNSSMonitor monitor;
    return monitor;
}

GNSSMonitor::SubscriptionId GNSSMonitor::subscribe(DataSubscriber subscriber)
{
    return impl_ ? impl_->subscribe(std::move(subscriber)) : kInvalidSubscriptionId;
}

bool GNSSMonitor::unsubscribe(const SubscriptionId subscription_id)
{
    return impl_ ? impl_->unsubscribe(subscription_id) : false;
}

bool GNSSMonitor::isReady() const
{
    return impl_ ? impl_->isReady() : false;
}
}  // namespace Location
