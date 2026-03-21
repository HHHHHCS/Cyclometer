class UIStore
{
    public:
        UIStore()
            : latest_navigation_()
            , latest_ride_()
            , settings_()
            , track_points_()
            , track_dirty_(true)
            , chrono_start_tp_(std::chrono::steady_clock::now())
            , chrono_paused_(false)
            , chrono_paused_elapsed_(std::chrono::seconds(0))
            , chrono_pause_tp_()
        {
            track_points_.reserve(kTrackPointMaxCount);
        }

        void onNavigationState(const Navigation::NavigationState &state)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_navigation_ = state;

            if (!state.position_valid)
            {
                return;
            }

            if (!std::isfinite(state.latitude) || !std::isfinite(state.longitude))
            {
                return;
            }

            if (std::fabs(state.latitude) < 0.000001 && std::fabs(state.longitude) < 0.000001)
            {
                return;
            }

            if (!track_points_.empty())
            {
                const TrackPoint &last_point = track_points_.back();
                const double latitude_delta_m = (state.latitude - last_point.latitude) * 110540.0;
                const double longitude_delta_m =
                    (state.longitude - last_point.longitude)
                    * 111320.0
                    * std::cos((float)state.latitude * (double)kPi / 180.0);
                const double move_distance_m =
                    std::sqrt(latitude_delta_m * latitude_delta_m
                              + longitude_delta_m * longitude_delta_m);

                if (move_distance_m < 1.5)
                {
                    return;
                }
            }

            track_points_.push_back(TrackPoint{state.latitude, state.longitude});
            if (track_points_.size() > kTrackPointMaxCount)
            {
                track_points_.erase(track_points_.begin());
            }

            track_dirty_ = true;
        }

        void onRideMetrics(const Ride::RideMetrics &metrics)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ride_ = metrics;
        }

        void toggleChronoPause()
        {
            std::lock_guard<std::mutex> lock(mutex_);

            if (chrono_paused_)
            {
                const auto paused_duration = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - chrono_pause_tp_);
                chrono_paused_elapsed_ += paused_duration;
                chrono_paused_ = false;
                return;
            }

            chrono_pause_tp_ = std::chrono::steady_clock::now();
            chrono_paused_ = true;
        }

        void resetChrono()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            chrono_start_tp_ = std::chrono::steady_clock::now();
            chrono_paused_elapsed_ = std::chrono::seconds(0);
            chrono_paused_ = false;
        }

        void toggleOrientation()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            settings_.orientation_mode =
                settings_.orientation_mode == OrientationMode::HEADING_UP
                ? OrientationMode::NORTH_UP
                : OrientationMode::HEADING_UP;
            track_dirty_ = true;
        }

        void toggleInvertColors()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            settings_.invert_colors = !settings_.invert_colors;
        }

        void cycleThreshold()
        {
            std::lock_guard<std::mutex> lock(mutex_);

            const uint8_t current_index = findThresholdIndex(settings_.mono_threshold);
            const uint8_t next_index = (current_index + 1) % kThresholdOptions.size();
            settings_.mono_threshold = kThresholdOptions[next_index];
        }

        UISettings currentSettings() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return settings_;
        }

        bool consumeTrackDirty()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool dirty = track_dirty_;
            track_dirty_ = false;
            return dirty;
        }

        UISnapshot buildSnapshot() const
        {
            UISnapshot snapshot;
            std::optional<Navigation::NavigationState> navigation_snapshot;
            std::optional<Ride::RideMetrics> ride_snapshot;
            std::chrono::steady_clock::time_point chrono_start_tp;
            std::chrono::steady_clock::time_point chrono_pause_tp;
            std::chrono::seconds chrono_paused_elapsed;
            bool chrono_paused = false;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                navigation_snapshot = latest_navigation_;
                ride_snapshot = latest_ride_;
                snapshot.settings = settings_;
                snapshot.track_points = track_points_;

                chrono_start_tp = chrono_start_tp_;
                chrono_pause_tp = chrono_pause_tp_;
                chrono_paused_elapsed = chrono_paused_elapsed_;
                chrono_paused = chrono_paused_;
            }

            if (navigation_snapshot.has_value())
            {
                const Navigation::NavigationState &navigation_state = navigation_snapshot.value();
                snapshot.has_gnss = true;
                snapshot.has_gnss = navigation_state.has_gnss;
                snapshot.has_imu = navigation_state.has_imu;
                snapshot.speed_kph = navigation_state.speed_kph;
                snapshot.altitude_m = navigation_state.altitude_m;
                snapshot.fix_type = navigation_state.fix_type;
                snapshot.latitude_wgs84 = navigation_state.latitude;
                snapshot.longitude_wgs84 = navigation_state.longitude;
                snapshot.heading_deg = navigation_state.heading_deg;
                snapshot.heading_valid = navigation_state.heading_valid;
                snapshot.roll_deg = navigation_state.roll_deg;
                snapshot.pitch_deg = navigation_state.pitch_deg;
                snapshot.temperature_c = navigation_state.temperature_c;
                snapshot.hdop = navigation_state.hdop;
                snapshot.hdop_valid = navigation_state.hdop_valid;
                snapshot.clock_valid = navigation_state.clock_valid;
                snapshot.local_hour = navigation_state.local_hour;
                snapshot.local_minute = navigation_state.local_minute;
                snapshot.latitude_longitude_valid = navigation_state.position_valid;
            }

            if (ride_snapshot.has_value())
            {
                snapshot.odometer_km = ride_snapshot->odometer_km;
                snapshot.trip_km = ride_snapshot->trip_km;
                snapshot.moving_time_seconds = ride_snapshot->moving_time_seconds;
                snapshot.moving = ride_snapshot->moving;
                snapshot.ride_metrics_valid = true;
            }

            if (chrono_paused)
            {
                const auto paused_duration = std::chrono::duration_cast<std::chrono::seconds>(
                    chrono_pause_tp - chrono_start_tp);
                const auto elapsed = paused_duration - chrono_paused_elapsed;
                snapshot.elapsed_seconds = elapsed.count() > 0
                    ? static_cast<uint32_t>(elapsed.count())
                    : 0;
            }
            else
            {
                const auto running_duration = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - chrono_start_tp);
                const auto elapsed = running_duration - chrono_paused_elapsed;
                snapshot.elapsed_seconds = elapsed.count() > 0
                    ? static_cast<uint32_t>(elapsed.count())
                    : 0;
            }

            return snapshot;
        }

    private:
        mutable std::mutex mutex_;
        std::optional<Navigation::NavigationState> latest_navigation_;
        std::optional<Ride::RideMetrics> latest_ride_;
        UISettings settings_;
        std::vector<TrackPoint> track_points_;
        bool track_dirty_;

        std::chrono::steady_clock::time_point chrono_start_tp_;
        bool chrono_paused_;
        std::chrono::seconds chrono_paused_elapsed_;
        std::chrono::steady_clock::time_point chrono_pause_tp_;
};
