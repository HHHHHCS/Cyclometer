#include "gnss_data_parser.h"

#include <cmath>
#include <string_view>

namespace
{
bool parseHexByte(const std::string_view text, uint8_t *value)
{
    if (value == nullptr || text.size() != 2)
    {
        return false;
    }

    unsigned int parsed = 0;
    const auto result = std::from_chars(text.data(), text.data() + text.size(), parsed, 16);
    if (result.ec != std::errc() || result.ptr != text.data() + text.size())
    {
        return false;
    }

    *value = static_cast<uint8_t>(parsed);
    return true;
}

bool parseNmeaUtcHms(const std::string &utc_text,
                     uint8_t *hour,
                     uint8_t *minute,
                     uint8_t *second)
{
    unsigned int parsed_hour = 0;
    unsigned int parsed_minute = 0;
    unsigned int parsed_second = 0;

    if (hour == nullptr || minute == nullptr || second == nullptr)
    {
        return false;
    }

    if (utc_text.size() < 6)
    {
        return false;
    }

    const std::string_view hh(utc_text.data(), 2);
    const std::string_view mm(utc_text.data() + 2, 2);
    const std::string_view ss(utc_text.data() + 4, 2);

    const auto hour_res = std::from_chars(hh.data(), hh.data() + hh.size(), parsed_hour);
    const auto minute_res = std::from_chars(mm.data(), mm.data() + mm.size(), parsed_minute);
    const auto second_res = std::from_chars(ss.data(), ss.data() + ss.size(), parsed_second);

    if (hour_res.ec != std::errc() || minute_res.ec != std::errc() || second_res.ec != std::errc())
    {
        return false;
    }

    if (parsed_hour >= 24 || parsed_minute >= 60 || parsed_second >= 60)
    {
        return false;
    }

    *hour = static_cast<uint8_t>(parsed_hour);
    *minute = static_cast<uint8_t>(parsed_minute);
    *second = static_cast<uint8_t>(parsed_second);
    return true;
}

double convertNmeaCoordinate(const double raw_value)
{
    const double sign = raw_value < 0.0 ? -1.0 : 1.0;
    const double abs_value = std::fabs(raw_value);
    const double degrees = std::floor(abs_value / 100.0);
    const double minutes = abs_value - degrees * 100.0;
    return sign * (degrees + minutes / 60.0);
}

Location::NMEA::FixType convertFixQualityToFixType(const Location::NMEA::FixQuality quality)
{
    using Location::NMEA::FixType;
    using Location::NMEA::FixQuality;

    if (quality == FixQuality::INVALID)
    {
        return FixType::NO_FIX;
    }

    return FixType::FIX_3D;
}
}

namespace Location
{
bool NMEAParser::validateChecksum(const std::string &raw_nmea)
{
    const size_t dollar_pos = raw_nmea.find('$');
    if (dollar_pos == std::string::npos)
    {
        return false;
    }

    const size_t asterisk_pos = raw_nmea.find('*', dollar_pos + 1);
    if (asterisk_pos == std::string::npos || asterisk_pos + 2 >= raw_nmea.length())
    {
        return false;
    }

    uint8_t checksum = 0;
    for (size_t index = dollar_pos + 1; index < asterisk_pos; ++index)
    {
        checksum ^= static_cast<uint8_t>(raw_nmea[index]);
    }

    uint8_t expected_checksum = 0;
    if (!parseHexByte(std::string_view(raw_nmea.data() + asterisk_pos + 1, 2), &expected_checksum))
    {
        return false;
    }

    return checksum == expected_checksum;
}

NMEA::SentenceType NMEAParser::identifySentenceType(const std::string& str) const
{
    const size_t dollar_pos = str.find('$');
    if (dollar_pos == std::string::npos || dollar_pos + 6 > str.size())
    {
        return NMEA::SentenceType::Unknown;
    }

    const std::string sentence_type = str.substr(dollar_pos + 3, 3);

    if (sentence_type == "GGA")
    {
        return NMEA::SentenceType::GGA;
    }
    if (sentence_type == "GLL")
    {
        return NMEA::SentenceType::GLL;
    }
    if (sentence_type == "GSA")
    {
        return NMEA::SentenceType::GSA;
    }
    if (sentence_type == "GSV")
    {
        return NMEA::SentenceType::GSV;
    }
    if (sentence_type == "RMC")
    {
        return NMEA::SentenceType::RMC;
    }
    if (sentence_type == "VTG")
    {
        return NMEA::SentenceType::VTG;
    }

    return NMEA::SentenceType::Unknown;
}

NMEA::DataClass NMEAParser::identifyDataClass(const std::string& str) const
{
    const size_t dollar_pos = str.find('$');
    if (dollar_pos == std::string::npos || dollar_pos + 3 > str.size())
    {
        return NMEA::DataClass::UNKNOWN;
    }

    const std::string talker_id = str.substr(dollar_pos + 1, 2);

    if (talker_id == "GP")
    {
        return NMEA::DataClass::GPS;
    }
    if (talker_id == "GL")
    {
        return NMEA::DataClass::GLONASS;
    }
    if (talker_id == "GA")
    {
        return NMEA::DataClass::GALILEO;
    }
    if (talker_id == "BD" || talker_id == "GB" || talker_id == "PQ")
    {
        return NMEA::DataClass::BEIDOU;
    }
    if (talker_id == "QZ")
    {
        return NMEA::DataClass::QZSS;
    }
    if (talker_id == "GN")
    {
        return NMEA::DataClass::INTEGRATE;
    }

    return NMEA::DataClass::UNKNOWN;
}

std::vector<std::string> NMEAParser::extractAllFields(const std::string& raw_nmea) const
{
    std::vector<std::string> fields;
    const size_t payload_end = raw_nmea.find('*');
    if (payload_end == std::string::npos)
    {
        return fields;
    }

    size_t start = 0;
    while (start <= payload_end)
    {
        const size_t end = raw_nmea.find(',', start);
        if (end == std::string::npos || end > payload_end)
        {
            fields.emplace_back(raw_nmea.substr(start, payload_end - start));
            break;
        }

        fields.emplace_back(raw_nmea.substr(start, end - start));
        start = end + 1;
    }

    return fields;
}

std::optional<NMEA::RMCData> NMEAParser::convertRMCData(const std::vector<std::string> &fields) const
{
    if (fields.size() < 11)
    {
        return std::nullopt;
    }

    const double raw_latitude = parseValue<double>(fields[2]).value_or(0.0);
    const double raw_longitude = parseValue<double>(fields[4]).value_or(0.0);

    return NMEA::RMCData
    {
        .time_utc = fields[0],
        .date = fields[8],
        .status = (fields[1] == "A"),
        .latitude = raw_latitude * (fields[3] == "N" ? 1.0 : -1.0),
        .longitude = raw_longitude * (fields[5] == "E" ? 1.0 : -1.0),
        .speed_over_ground_knots = parseValue<double>(fields[6]).value_or(0.0),
        .track_angle_degrees = parseValue<double>(fields[7]).value_or(0.0),
        .magnetic_variation = parseValue<double>(fields[9]).value_or(0.0)
                              * (fields[10] == "E" ? 1.0 : -1.0),
    };
}

std::optional<NMEA::GGAData> NMEAParser::convertGGAData(const std::vector<std::string> &fields) const
{
    if (fields.size() < 14)
    {
        return std::nullopt;
    }

    const double raw_latitude = parseValue<double>(fields[1]).value_or(0.0);
    const double raw_longitude = parseValue<double>(fields[3]).value_or(0.0);

    return NMEA::GGAData
    {
        .time_utc = fields[0],
        .latitude = raw_latitude * (fields[2] == "N" ? 1.0 : -1.0),
        .longitude = raw_longitude * (fields[4] == "E" ? 1.0 : -1.0),
        .fix_quality = static_cast<NMEA::FixQuality>(parseValue<int>(fields[5]).value_or(0)),
        .num_sv_in_use = static_cast<uint8_t>(parseValue<int>(fields[6]).value_or(0)),
        .hdop = parseValue<double>(fields[7]).value_or(0.0),
        .altitude_m = parseValue<double>(fields[8]).value_or(0.0),
        .geoidal_separation_m = parseValue<double>(fields[10]).value_or(0.0),
        .dgps_age = static_cast<uint8_t>(parseValue<int>(fields[12]).value_or(0)),
        .dgps_station_id = static_cast<uint16_t>(parseValue<int>(fields[13]).value_or(0)),
    };
}

std::optional<NMEA::GSAData> NMEAParser::convertGSAData(const std::vector<std::string> &fields) const
{
    if (fields.size() < 17)
    {
        return std::nullopt;
    }

    NMEA::GSAData gsa_data
    {
        .mode = (fields[0] == "M") ? NMEA::Mode::MANUAL
                : (fields[0] == "A") ? NMEA::Mode::AUTONOMOUS
                                       : NMEA::Mode::INVALID,
        .fix_type = static_cast<NMEA::FixType>(parseValue<int>(fields[1]).value_or(1)),
        .dop = {
            parseValue<double>(fields[14]).value_or(0.0),
            parseValue<double>(fields[15]).value_or(0.0),
            parseValue<double>(fields[16]).value_or(0.0),
        },
        .sv_id_in_use = {},
    };

    for (size_t index = 2; index < 14; ++index)
    {
        if (fields[index].empty())
        {
            continue;
        }

        const auto sv_id = parseValue<int>(fields[index]);
        if (sv_id.has_value())
        {
            gsa_data.sv_id_in_use.emplace_back(static_cast<NMEA::SVIDValType>(sv_id.value()));
        }
    }

    return gsa_data;
}

std::optional<NMEA::GSVData> NMEAParser::convertGSVData(const std::vector<std::string> &fields) const
{
    if (fields.size() < 3)
    {
        return std::nullopt;
    }

    NMEA::GSVData gsv_data
    {
        .num_msg = static_cast<uint8_t>(parseValue<int>(fields[0]).value_or(0)),
        .msg_number = static_cast<uint8_t>(parseValue<int>(fields[1]).value_or(0)),
        .num_sv_in_view = static_cast<uint8_t>(parseValue<int>(fields[2]).value_or(0)),
        .sv = {},
    };

    for (size_t index = 3; index + 3 < fields.size(); index += NMEA::STC_GSV_SV_INFO_FIELD_NUM)
    {
        gsv_data.sv.emplace_back(NMEA::GSVData::SatelliteInfo {
            .sv_id = static_cast<NMEA::SVIDValType>(parseValue<int>(fields[index]).value_or(0)),
            .elevation = parseValue<int>(fields[index + 1]).value_or(0),
            .azimuth = parseValue<int>(fields[index + 2]).value_or(0),
            .snr = parseValue<int>(fields[index + 3]).value_or(0),
        });
    }

    return gsv_data;
}

std::optional<NMEA::VTGData> NMEAParser::convertVTGData(const std::vector<std::string> &fields) const
{
    if (fields.size() < 9)
    {
        return std::nullopt;
    }

    return NMEA::VTGData
    {
        .true_track = parseValue<double>(fields[0]).value_or(0.0),
        .magnetic_track = parseValue<double>(fields[2]).value_or(0.0),
        .speed_knots = parseValue<double>(fields[4]).value_or(0.0),
        .speed_kph = parseValue<double>(fields[6]).value_or(0.0),
        .mode = (fields[8] == "A") ? NMEA::Mode::AUTONOMOUS
                : (fields[8] == "D") ? NMEA::Mode::DIFFERENTIAL
                : (fields[8] == "E") ? NMEA::Mode::ESTIMATED
                : (fields[8] == "M") ? NMEA::Mode::MANUAL
                : (fields[8] == "S") ? NMEA::Mode::SIMULATOR
                : (fields[8] == "N") ? NMEA::Mode::NOT_VALID
                                     : NMEA::Mode::INVALID,
    };
}

bool NMEAParser::parse(const std::string& raw_nmea)
{
    if (!validateChecksum(raw_nmea))
    {
        return false;
    }

    std::vector<std::string> fields = extractAllFields(raw_nmea);
    if (fields.empty() || fields[0].empty())
    {
        return false;
    }

    const NMEA::SentenceType sentence_type = identifySentenceType(fields[0]);
    if (sentence_type == NMEA::SentenceType::Unknown)
    {
        return false;
    }

    const NMEA::DataClass data_class = identifyDataClass(fields[0]);
    if (data_class == NMEA::DataClass::UNKNOWN)
    {
        return false;
    }

    const size_t class_index = static_cast<size_t>(data_class);
    if (class_index >= all_data_.size())
    {
        return false;
    }

    fields.erase(fields.begin());

    NMEA::DataType sentence_data(std::nullopt);
    switch (sentence_type)
    {
        case NMEA::SentenceType::RMC:
        {
            if (auto data = convertRMCData(fields); data.has_value())
            {
                sentence_data = data.value();
            }
            break;
        }
        case NMEA::SentenceType::VTG:
        {
            if (auto data = convertVTGData(fields); data.has_value())
            {
                sentence_data = data.value();
            }
            break;
        }
        case NMEA::SentenceType::GGA:
        {
            if (auto data = convertGGAData(fields); data.has_value())
            {
                sentence_data = data.value();
            }
            break;
        }
        case NMEA::SentenceType::GSA:
        {
            if (auto data = convertGSAData(fields); data.has_value())
            {
                sentence_data = data.value();
            }
            break;
        }
        case NMEA::SentenceType::GSV:
        {
            if (auto data = convertGSVData(fields); data.has_value())
            {
                sentence_data = data.value();
            }
            break;
        }
        case NMEA::SentenceType::GLL:
        case NMEA::SentenceType::Unknown:
        default:
        {
            break;
        }
    }

    if (std::get_if<std::nullopt_t>(&sentence_data) != nullptr)
    {
        return false;
    }

    GNSSData &data_slot = all_data_[class_index];
    bool position_updated = false;
    bool motion_updated = false;

    if (const auto *rmc_data = std::get_if<NMEA::RMCData>(&sentence_data))
    {
        data_slot.utc_valid = parseNmeaUtcHms(rmc_data->time_utc,
                                              &data_slot.utc_hour,
                                              &data_slot.utc_minute,
                                              &data_slot.utc_second);
        data_slot.timestamp = std::chrono::system_clock::now();
        data_slot.latitude = convertNmeaCoordinate(rmc_data->latitude);
        data_slot.longitude = convertNmeaCoordinate(rmc_data->longitude);
        position_updated = rmc_data->status;
    }

    if (const auto *vtg_data = std::get_if<NMEA::VTGData>(&sentence_data))
    {
        data_slot.speed_kph = vtg_data->speed_kph;
        data_slot.true_track = vtg_data->true_track;
        motion_updated = true;
    }

    if (const auto *gga_data = std::get_if<NMEA::GGAData>(&sentence_data))
    {
        data_slot.altitude_m = gga_data->altitude_m;
        data_slot.fix_type = convertFixQualityToFixType(gga_data->fix_quality);
    }

    if (const auto *gsa_data = std::get_if<NMEA::GSAData>(&sentence_data))
    {
        data_slot.fix_type = gsa_data->fix_type;
        data_slot.dop = gsa_data->dop;
    }

    if (position_updated)
    {
        has_position_[class_index] = true;
    }

    if (motion_updated)
    {
        has_motion_[class_index] = true;
    }

    if (has_position_[class_index] && has_motion_[class_index])
    {
        data_slot.completed = true;
        current_data_ = data_slot;
        current_data_.completed = true;

        data_slot.completed = false;
        has_position_[class_index] = false;
        has_motion_[class_index] = false;
    }

    return true;
}
}  // namespace Location
