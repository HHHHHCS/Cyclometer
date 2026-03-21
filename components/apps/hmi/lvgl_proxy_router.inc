enum class UIPage : uint8_t
{
    MAP = 0,
    SETTINGS,
    SYSTEM,
};

enum class SettingsItem : uint8_t
{
    ORIENTATION = 0,
    INVERT,
    THRESHOLD,
    ITEM_MAX,
};

enum class SystemItem : uint8_t
{
    FORCE_FULL = 0,
    RESET_STATS,
    REFRESH_POLICY,
    ITEM_MAX,
};

enum class RefreshPolicy : uint8_t
{
    AUTO = 0,
    FULL_ONLY,
};

enum class OrientationMode : uint8_t
{
    HEADING_UP = 0,
    NORTH_UP,
};

enum class MapMode : uint8_t
{
    FOLLOW_HEADING_UP = 0,
    FOLLOW_NORTH_UP,
    PAN_BROWSE,
    GPS_LOST,
};

struct TrackPoint
{
    double latitude;
    double longitude;
};

struct UISettings
{
    OrientationMode orientation_mode = OrientationMode::HEADING_UP;
    bool invert_colors = false;
    uint8_t mono_threshold = 128;
};

struct UISnapshot
{
    float speed_kph = 0.0f;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float heading_deg = 0.0f;
    float altitude_m = 0.0f;
    float temperature_c = 0.0f;
    float hdop = 0.0f;
    double latitude_wgs84 = 0.0;
    double longitude_wgs84 = 0.0;
    bool hdop_valid = false;
    bool has_gnss = false;
    bool has_imu = false;
    bool heading_valid = false;
    bool clock_valid = false;
    bool latitude_longitude_valid = false;
    uint8_t local_hour = 0;
    uint8_t local_minute = 0;
    uint32_t elapsed_seconds = 0;
    uint32_t moving_time_seconds = 0;
    double odometer_km = 0.0;
    double trip_km = 0.0;
    bool moving = false;
    bool ride_metrics_valid = false;
    Navigation::NavFixType fix_type = Navigation::NavFixType::NO_FIX;
    UISettings settings;
    std::vector<TrackPoint> track_points;
};

const char *fixTypeToText(const Navigation::NavFixType fix_type)
{
    using Navigation::NavFixType;

    switch (fix_type)
    {
        case NavFixType::FIX_3D:
        {
            return "3D";
        }
        case NavFixType::FIX_2D:
        {
            return "2D";
        }
        case NavFixType::NO_FIX:
        {
            return "NOFIX";
        }
        case NavFixType::UNKNOWN:
        default:
        {
            return "UNK";
        }
    }
}

void formatChronoText(const uint32_t elapsed_seconds,
                      char *buffer,
                      const size_t buffer_size)
{
    const uint32_t hours = elapsed_seconds / 3600;
    const uint32_t minutes = (elapsed_seconds % 3600) / 60;
    const uint32_t seconds = elapsed_seconds % 60;

    if (buffer == nullptr || buffer_size == 0)
    {
        return;
    }

    if (hours > 0)
    {
        (void)snprintf(buffer,
                       buffer_size,
                       "%02u:%02u:%02u",
                       static_cast<unsigned int>(hours),
                       static_cast<unsigned int>(minutes),
                       static_cast<unsigned int>(seconds));
        return;
    }

    (void)snprintf(buffer,
                   buffer_size,
                   "%02u:%02u",
                   static_cast<unsigned int>(minutes),
                   static_cast<unsigned int>(seconds));
}

const char *orientationModeToText(const OrientationMode mode)
{
    switch (mode)
    {
        case OrientationMode::HEADING_UP:
        {
            return "HEADING_UP";
        }
        case OrientationMode::NORTH_UP:
        default:
        {
            return "NORTH_UP";
        }
    }
}

const char *mapModeToText(const MapMode mode)
{
    switch (mode)
    {
        case MapMode::FOLLOW_HEADING_UP:
        {
            return "MODE: HDG";
        }
        case MapMode::FOLLOW_NORTH_UP:
        {
            return "MODE: NTH";
        }
        case MapMode::PAN_BROWSE:
        {
            return "MODE: PAN";
        }
        case MapMode::GPS_LOST:
        default:
        {
            return "MODE: LOST";
        }
    }
}

const char *refreshModeToText(const enum DisplayRefreshMode mode)
{
    return mode == DISPLAY_REFRESH_MODE_FULL ? "FULL" : "PART";
}

const char *refreshPolicyToText(const RefreshPolicy policy)
{
    switch (policy)
    {
        case RefreshPolicy::FULL_ONLY:
        {
            return "FULL";
        }
        case RefreshPolicy::AUTO:
        default:
        {
            return "AUTO";
        }
    }
}

uint8_t findThresholdIndex(const uint8_t threshold)
{
    uint8_t index;

    for (index = 0; index < kThresholdOptions.size(); ++index)
    {
        if (kThresholdOptions[index] == threshold)
        {
            return index;
        }
    }

    return 1;
}

class UIRouter
{
    public:
        UIPage currentPage() const
        {
            return current_page_;
        }

        SettingsItem currentSettingsItem() const
        {
            return current_settings_item_;
        }

        SystemItem currentSystemItem() const
        {
            return current_system_item_;
        }

        void nextPage()
        {
            const uint8_t next_page = (static_cast<uint8_t>(current_page_) + 1u)
                % 3u;
            current_page_ = static_cast<UIPage>(next_page);
        }

        void nextSettingsItem()
        {
            const uint8_t next_item =
                (static_cast<uint8_t>(current_settings_item_) + 1)
                % static_cast<uint8_t>(SettingsItem::ITEM_MAX);
            current_settings_item_ = static_cast<SettingsItem>(next_item);
        }

        void nextSystemItem()
        {
            const uint8_t next_item =
                (static_cast<uint8_t>(current_system_item_) + 1)
                % static_cast<uint8_t>(SystemItem::ITEM_MAX);
            current_system_item_ = static_cast<SystemItem>(next_item);
        }

    private:
        UIPage current_page_ = UIPage::MAP;
        SettingsItem current_settings_item_ = SettingsItem::ORIENTATION;
        SystemItem current_system_item_ = SystemItem::FORCE_FULL;
};

class MapModeController
{
    public:
        void update(const UISnapshot &snapshot)
        {
            if (!snapshot.has_gnss || snapshot.fix_type == Navigation::NavFixType::NO_FIX)
            {
                mode_ = MapMode::GPS_LOST;
                return;
            }

            if (snapshot.settings.orientation_mode == OrientationMode::HEADING_UP)
            {
                mode_ = snapshot.heading_valid
                    ? MapMode::FOLLOW_HEADING_UP
                    : MapMode::FOLLOW_NORTH_UP;
                return;
            }

            mode_ = MapMode::FOLLOW_NORTH_UP;
        }

        MapMode mode() const
        {
            return mode_;
        }

    private:
        MapMode mode_ = MapMode::FOLLOW_HEADING_UP;
};
