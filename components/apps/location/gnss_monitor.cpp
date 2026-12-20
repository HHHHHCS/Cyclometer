#include "location/gnss_monitor.h"

#include <atomic>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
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
/* Periodic status line cadence: fast enough to see the module come alive,
 * slow enough that the serial log stays readable. */
constexpr auto kStatusLogInterval = std::chrono::seconds(2);
/* A fix older than this is reported as "no fix" even if sentences keep
 * arriving (the module streams NMEA without a valid position). */
constexpr auto kFixFreshnessWindow = std::chrono::seconds(5);
constexpr size_t kStatusSentenceMaxChars = 96;
/* A module that is absent, unpowered or miswired never sends a sentence. Keep
 * the periodic reminder, but make a persistent absence low-noise: the first
 * kNoDataWarnBurstLines lines stay on the normal cadence, then the interval
 * stretches so a manual serial log stays readable. */
constexpr uint32_t kNoDataWarnBurstLines = 3;
constexpr auto kNoDataWarnRepeatInterval = std::chrono::seconds(30);
const char *fixTypeToString(const Location::NMEA::FixType fix_type)
{
    switch (fix_type)
    {
        case Location::NMEA::FixType::FIX_2D:
        {
            return "2D";
        }
        case Location::NMEA::FixType::FIX_3D:
        {
            return "3D";
        }
        case Location::NMEA::FixType::NO_FIX:
        {
            return "NO_FIX";
        }
        case Location::NMEA::FixType::UNKNOWN:
        default:
        {
            return "UNKNOWN";
        }
    }
}

enum class SatelliteField
{
    NONE = 0,
    IN_USE,
    IN_VIEW,
};

/* Satellite count carried by one raw sentence, extracted locally so the shared
 * parser and the GNSSData contract stay untouched: GGA field 7 is the number
 * of satellites in use, GSV field 3 the number in view. */
/* Minimal mirror of the shared parser's checksum rule (NMEAParser::
 * validateChecksum is protected and cannot be reused here): a sentence is only
 * scanned when it carries the `*` + 2 hex digit trailer with a matching XOR
 * checksum. A corrupt sentence therefore cannot move the satellite counters
 * while the `parsed` counter stays put. */
bool hasValidNmeaChecksum(const std::string &sentence)
{
    const size_t dollar_pos = sentence.find('$');
    if (dollar_pos == std::string::npos)
    {
        return false;
    }

    const size_t asterisk_pos = sentence.find('*', dollar_pos + 1U);
    if (asterisk_pos == std::string::npos || (asterisk_pos + 2U) >= sentence.size())
    {
        return false;
    }

    uint8_t checksum = 0;
    for (size_t index = dollar_pos + 1U; index < asterisk_pos; ++index)
    {
        checksum ^= static_cast<uint8_t>(sentence[index]);
    }

    unsigned int expected = 0;
    const std::string_view hex(sentence.data() + asterisk_pos + 1U, 2U);
    const auto result = std::from_chars(hex.data(), hex.data() + hex.size(), expected, 16);

    return result.ec == std::errc()
        && result.ptr == hex.data() + hex.size()
        && static_cast<uint8_t>(expected) == checksum;
}

SatelliteField extractSatelliteField(const std::string &sentence, int *value)
{
    if (value == nullptr)
    {
        return SatelliteField::NONE;
    }

    const size_t dollar_pos = sentence.find('$');
    if (dollar_pos == std::string::npos || (dollar_pos + 6U) > sentence.size())
    {
        return SatelliteField::NONE;
    }

    if (!hasValidNmeaChecksum(sentence))
    {
        return SatelliteField::NONE;
    }

    /* Fields end at the checksum trailer: parsing must never run into the
     * `*hh` suffix or any trailing bytes. */
    const size_t payload_end = sentence.find('*', dollar_pos + 1U);

    const std::string sentence_type = sentence.substr(dollar_pos + 3U, 3U);
    size_t target_index = 0;
    SatelliteField field = SatelliteField::NONE;

    if (sentence_type == "GGA")
    {
        target_index = 6U;
        field = SatelliteField::IN_USE;
    }
    else if (sentence_type == "GSV")
    {
        target_index = 2U;
        field = SatelliteField::IN_VIEW;
    }
    else
    {
        return SatelliteField::NONE;
    }

    size_t pos = sentence.find(',', dollar_pos);
    if (pos == std::string::npos)
    {
        return SatelliteField::NONE;
    }
    ++pos;

    for (size_t index = 0; ; ++index)
    {
        const size_t end = sentence.find(',', pos);
        const size_t field_end =
            (end == std::string::npos || end > payload_end) ? payload_end : end;

        if (index == target_index)
        {
            const std::string text = sentence.substr(pos, field_end - pos);
            int parsed = 0;
            const auto result = std::from_chars(text.data(),
                                                text.data() + text.size(),
                                                parsed);
            if (result.ec != std::errc() || text.empty())
            {
                return SatelliteField::NONE;
            }

            *value = parsed;
            return field;
        }

        if (end == std::string::npos || end >= payload_end)
        {
            break;
        }

        pos = end + 1U;
    }

    return SatelliteField::NONE;
}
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
                        }
                        else
                        {
                            {
                                std::lock_guard<std::mutex> lock(raw_nmea_mutex_);
                                raw_nmea_.push_back(one_char);

                                if (one_char == '\n')
                                {
                                    sentences_received_.fetch_add(1, std::memory_order_relaxed);
                                }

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
                }

                void parserLoop()
                {
                    while (!stop_flag_.load(std::memory_order_acquire))
                    {
                        std::unique_lock<std::mutex> lock(raw_nmea_mutex_);
                        /* The timeout doubles as the status-line tick so the
                         * periodic print also happens when the module stays
                         * silent (no complete sentence to wait for). */
                        (void)parse_condition_.wait_for(lock,
                                                        kStatusLogInterval,
                                                        [this]() {
                                                            return stop_flag_.load(std::memory_order_relaxed)
                                                                || hasCompleteSentenceLocked();
                                                        });

                        if (stop_flag_.load(std::memory_order_acquire))
                        {
                            break;
                        }

                        std::optional<std::string> sentence = popSentenceLocked();
                        lock.unlock();

                        if (sentence.has_value())
                        {
                            handleSentence(sentence.value());
                        }

                        logStatusIfDue();
                    }
                }

                /* Feed one raw sentence to the parser and record the
                 * diagnostics the periodic status line needs. */
                void handleSentence(const std::string &sentence)
                {
                    rememberLastSentence(sentence);

                    int satellites = 0;
                    switch (extractSatelliteField(sentence, &satellites))
                    {
                        case SatelliteField::IN_USE:
                        {
                            satellites_in_use_ = satellites;
                            break;
                        }
                        case SatelliteField::IN_VIEW:
                        {
                            satellites_in_view_ = satellites;
                            break;
                        }
                        case SatelliteField::NONE:
                        default:
                        {
                            break;
                        }
                    }

                    if (!data_parser_)
                    {
                        return;
                    }

                    PLATFORM_LOGD(kGnssMonitorLogTag, "Parse NMEA: %s", sentence.c_str());
                    if (!data_parser_->parse(sentence))
                    {
                        return;
                    }
                    ++sentences_parsed_ok_;

                    const std::optional<GNSSData> data = data_parser_->takeData();
                    if (!data.has_value() || !data_callback_)
                    {
                        return;
                    }

                    data_callback_(data.value());
                    last_fix_ = data.value();
                    have_fix_ = true;
                    last_fix_time_ = std::chrono::steady_clock::now();
                    PLATFORM_LOGI(kGnssMonitorLogTag,
                                  "GNSS data ts[%lld] lat[%f] lon[%f] alt[%f] spd[%f] trk[%f]",
                                  static_cast<long long>(std::chrono::system_clock::to_time_t(data->timestamp)),
                                  data->latitude,
                                  data->longitude,
                                  data->altitude_m,
                                  data->speed_kph,
                                  data->true_track);
                }

                void rememberLastSentence(const std::string &sentence)
                {
                    const size_t end = sentence.find_first_of("\r\n");
                    last_sentence_ = sentence.substr(0, (end == std::string::npos)
                                                            ? sentence.size()
                                                            : end);

                    if (last_sentence_.size() > kStatusSentenceMaxChars)
                    {
                        last_sentence_.resize(kStatusSentenceMaxChars);
                    }
                }

                /* One status line every kStatusLogInterval that works with and
                 * without a fix: sentence counters prove the module is talking,
                 * and the fix block reports either the current position or an
                 * explicit no-data / no-fix indication. */
                void logStatusIfDue()
                {
                    const auto now = std::chrono::steady_clock::now();

                    const uint32_t sentences_received =
                        sentences_received_.load(std::memory_order_relaxed);

                    /* A silent module keeps its periodic signal, but once the
                     * absence is clearly persistent the reminder slows down
                     * instead of filling a hand-read serial log. */
                    const bool no_data = (sentences_received == 0U);
                    const auto interval =
                        (no_data && no_data_status_logs_ >= kNoDataWarnBurstLines)
                            ? kNoDataWarnRepeatInterval
                            : kStatusLogInterval;

                    if (have_last_status_log_ && (now - last_status_log_) < interval)
                    {
                        return;
                    }
                    have_last_status_log_ = true;
                    last_status_log_ = now;

                    if (no_data)
                    {
                        ++no_data_status_logs_;
                        int cfg_tx_pin = -1;
                        int cfg_rx_pin = -1;
                        gnss_dev_get_uart_pins(&cfg_tx_pin, &cfg_rx_pin);
                        PLATFORM_LOGW(kGnssMonitorLogTag,
                                      "GNSS status: no data - 0 sentences on UART; check module power, TX/RX wiring (TX=IO%d RX=IO%d) and baud rate.",
                                      cfg_tx_pin,
                                      cfg_rx_pin);
                        return;
                    }
                    no_data_status_logs_ = 0;

                    /* Only a 2D/3D fix prints position fields: a data frame
                     * whose fix type is NO_FIX/UNKNOWN (for example RMC status
                     * A with GGA quality 0) falls through to the no-fix line
                     * so latitude/longitude are never printed next to
                     * fix=NO_FIX. */
                    const bool fix_fresh = have_fix_
                        && (last_fix_.fix_type == NMEA::FixType::FIX_2D
                            || last_fix_.fix_type == NMEA::FixType::FIX_3D)
                        && ((now - last_fix_time_) <= kFixFreshnessWindow);

                    if (!fix_fresh)
                    {
                        const int64_t last_fix_age_ms = have_fix_
                            ? std::chrono::duration_cast<std::chrono::milliseconds>(now - last_fix_time_).count()
                            : -1;

                        PLATFORM_LOGW(kGnssMonitorLogTag,
                                      "GNSS status: sentences=%u parsed=%u sats_use=%d sats_view=%d no_fix=1 last_fix=%s last_fix_age_ms=%lld last=\"%s\"",
                                      (unsigned)sentences_received,
                                      (unsigned)sentences_parsed_ok_,
                                      satellites_in_use_,
                                      satellites_in_view_,
                                      fixTypeToString(have_fix_ ? last_fix_.fix_type
                                                                : NMEA::FixType::NO_FIX),
                                      (long long)last_fix_age_ms,
                                      last_sentence_.c_str());
                        return;
                    }

                    PLATFORM_LOGI(kGnssMonitorLogTag,
                                  "GNSS status: sentences=%u parsed=%u fix=%s sats_use=%d sats_view=%d lat=%.6f lon=%.6f spd=%.2f km/h",
                                  (unsigned)sentences_received,
                                  (unsigned)sentences_parsed_ok_,
                                  fixTypeToString(last_fix_.fix_type),
                                  satellites_in_use_,
                                  satellites_in_view_,
                                  last_fix_.latitude,
                                  last_fix_.longitude,
                                  last_fix_.speed_kph);
                }

            private:
                uint8_t id_;
                std::thread reader_thread_;
                std::thread parser_thread_;
                std::atomic_bool stop_flag_;
                std::atomic_bool running_;
                bool initialized_;
                std::atomic<uint32_t> sentences_received_{0};

                std::string raw_nmea_;
                std::mutex raw_nmea_mutex_;
                std::condition_variable parse_condition_;

                std::unique_ptr<GNSSDataParser> data_parser_;
                DataCallback data_callback_;

                uint32_t sentences_parsed_ok_ = 0;
                int satellites_in_use_ = -1;
                int satellites_in_view_ = -1;
                std::string last_sentence_;
                GNSSData last_fix_{};
                bool have_fix_ = false;
                uint32_t no_data_status_logs_ = 0;
                std::chrono::steady_clock::time_point last_fix_time_{};
                bool have_last_status_log_ = false;
                std::chrono::steady_clock::time_point last_status_log_{};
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
