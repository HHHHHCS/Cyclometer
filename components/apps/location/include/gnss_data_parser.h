#pragma once

#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "nmea_data_def.h"

namespace Location
{
struct GNSSData
{
    std::chrono::system_clock::time_point timestamp{};
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude_m = 0.0;
    double true_track = 0.0;
    double speed_kph = 0.0;
    std::array<double, NMEA::DOP_SIZE> dop{0.0, 0.0, 0.0};
    uint8_t utc_hour = 0;
    uint8_t utc_minute = 0;
    uint8_t utc_second = 0;
    bool utc_valid = false;
    NMEA::FixType fix_type = NMEA::FixType::NO_FIX;
    bool completed = false;
};

class GNSSDataParser
{
    public:
        virtual ~GNSSDataParser() = default;

        virtual bool parse(const std::string& raw) = 0;

        std::optional<GNSSData> takeData()
        {
            if (!current_data_.completed)
            {
                return std::nullopt;
            }

            GNSSData data = current_data_;
            current_data_.completed = false;
            return data;
        }

    protected:
        template<typename T>
        std::optional<T> parseValue(const std::string& field) const
        {
            if (field.empty())
            {
                return std::nullopt;
            }

            T value = {};
            const auto result = std::from_chars(field.data(), field.data() + field.size(), value);
            if (result.ec == std::errc())
            {
                return value;
            }

            return std::nullopt;
        }

        virtual bool validateChecksum(const std::string& raw)
        {
            (void)raw;
            return true;
        }

    protected:
        GNSSData current_data_;
};

class NMEAParser : public GNSSDataParser
{
    public:
        NMEAParser() = default;
        ~NMEAParser() override = default;

        bool parse(const std::string& raw_nmea) override;

    protected:
        bool validateChecksum(const std::string& raw_nmea) override;

    private:
        NMEA::SentenceType identifySentenceType(const std::string& str) const;
        NMEA::DataClass identifyDataClass(const std::string& str) const;

        std::vector<std::string> extractAllFields(const std::string& raw_nmea) const;

        std::optional<NMEA::RMCData> convertRMCData(const std::vector<std::string>& fields) const;
        std::optional<NMEA::GGAData> convertGGAData(const std::vector<std::string>& fields) const;
        std::optional<NMEA::GSAData> convertGSAData(const std::vector<std::string>& fields) const;
        std::optional<NMEA::GSVData> convertGSVData(const std::vector<std::string>& fields) const;
        std::optional<NMEA::VTGData> convertVTGData(const std::vector<std::string>& fields) const;

    private:
        std::array<GNSSData, NMEA::DataClass::DATA_CLASS_MAX> all_data_{};
        std::array<bool, NMEA::DataClass::DATA_CLASS_MAX> has_position_{};
        std::array<bool, NMEA::DataClass::DATA_CLASS_MAX> has_motion_{};
};
}  // namespace Location
