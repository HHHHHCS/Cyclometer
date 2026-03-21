#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>


namespace Location
{
namespace NMEA
{
    using SVIDValType = uint16_t;

    using DataType = std::variant<
    struct RMCData,
    struct GGAData,
    struct GSAData,
    struct GSVData,
    struct VTGData,
    std::nullopt_t
    >;

    constexpr uint16_t STC_RAW_MAX_LENGTH = 256;
    constexpr uint8_t STC_GSA_MAX_SV_IN_USE = 12;
    constexpr uint8_t STC_GSV_MAX_SV_IN_MSG = 4;
    constexpr uint8_t STC_GSV_SV_INFO_FIELD_NUM = 4;
    constexpr uint8_t DOP_SIZE = 3;

    enum DataClass
    {
        INTEGRATE,
        GPS,
        GLONASS,
        GALILEO,
        BEIDOU,
        QZSS,
        DATA_CLASS_MAX,
        UNKNOWN = DATA_CLASS_MAX
    };

    enum class SentenceType
    {
        Unknown,
        GGA,
        GLL,
        GSA,
        GSV,
        RMC,
        VTG,
    };

    enum class FixType
    {
        UNKNOWN,
        NO_FIX,
        FIX_2D,
        FIX_3D,
        FIX_TYPE_MAX
    };

    /**
     * @enum FixQuality
     * @brief Fixing qualities of system fix
     *  0 - invalid
     *  1 - GPS fix
     *  2 - Differential GPS fix (DGNSS), SBAS, OmniSTAR VBS, Beacon, RTX in GVBS mode
     *  3 - Not applicable
     *  4 - RTK Fixed, xFill, RTX
     *  5 - RTK Float, OmniSTAR XP/HP, Location RTK, QZSS CLAS
     *  6 - INS Dead reckoning
     */
    enum class FixQuality
    {
        INVALID,
        GPS_FIX,
        DGPS_FIX,
        NOT_APPLICABLE,
        RTK_FIXED,
        RTK_FLOAT,
        INS_DEAD_RECKONING,
        FIX_QUALITY_MAX
    };

    enum class Mode
    {
        INVALID,
        AUTONOMOUS,
        DIFFERENTIAL,
        ESTIMATED,
        MANUAL,
        SIMULATOR,
        NOT_VALID,
        MODE_INDICATOR_MAX
    };

#pragma pack(push, 1)
    struct RMCData
    {
        std::string time_utc;

        // DDMMYY
        std::string date;

        /**
         * Status:
         *  true - active (valid)
         *  false - void (invalid)
         */
        bool status;
        double latitude;
        double longitude;
        double speed_over_ground_knots;
        double track_angle_degrees;
        double magnetic_variation;
    };

    struct GGAData
    {
        std::string time_utc;
        double latitude;
        double longitude;

        FixQuality fix_quality;
        uint8_t num_sv_in_use;
        double hdop;

        // Orthometric height (MSL reference)
        double altitude_m;
        double geoidal_separation_m;

        // Age of differential GPS data (seconds)
        uint8_t dgps_age;
        uint16_t dgps_station_id;
    };

    struct GSAData
    {
        Mode mode;
        FixType fix_type;

        /**
         * Index:
         *      0 - PDOP, Position Dilution of Precision
         *      1 - HDOP, Horizontal Dilution of Precision
         *      2 - VDOP, Vertical Dilution of Precision
         **/
        std::array<double, DOP_SIZE> dop;

        std::vector<SVIDValType> sv_id_in_use;
    };

    struct VTGData
    {
        // True track made good (degrees)
        double true_track;
        // Magnetic track made good (degrees)
        double magnetic_track;
        // Speed over ground in knots
        double speed_knots;
        // Speed over ground in km/h
        double speed_kph;
        // 'A' = Autonomous, 'D' = Differential, 'E' = Estimated, 'N' = Data not valid
        Mode mode;
    };

    struct GSVData
    {
        uint8_t num_msg;
        uint8_t msg_number;
        uint8_t num_sv_in_view;
        struct SatelliteInfo
        {
            SVIDValType sv_id;
            // Elevation in degrees
            int elevation;
            // Azimuth in degrees
            int azimuth;
            // Signal-to-noise ratio in dBHz
            int snr;
        };
        std::vector<SatelliteInfo> sv;
    };
#pragma pack(pop)

};
};
