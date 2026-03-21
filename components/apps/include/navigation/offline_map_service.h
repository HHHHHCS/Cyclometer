#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace Navigation
{
enum class OfflineMapPackageStatus : uint8_t
{
    READY = 0,
    PACKAGE_MISSING,
    PACKAGE_INVALID,
    PACKAGE_CORRUPT,
};

enum class OfflineMapViewportStatus : uint8_t
{
    VIEW_READY = 0,
    VIEW_UNAVAILABLE,
    OUT_OF_COVERAGE,
};

enum class OfflineMapOrientationMode : uint8_t
{
    NORTH_UP = 0,
    HEADING_UP,
};

enum class OfflineMapRoadOverlayState : uint8_t
{
    EMPTY = 0,
    READY,
};

enum class OfflineMapRoadOverlayFormat : uint8_t
{
    NONE = 0,
    BITMAP_1BPP_VIEW,
};

struct OfflineMapViewportRequest
{
    double center_lat_wgs84 = 0.0;
    double center_lon_wgs84 = 0.0;
    uint16_t viewport_width_px = 0;
    uint16_t viewport_height_px = 0;
    bool heading_valid = false;
    float heading_deg = 0.0f;
};

struct OfflineMapLandmark
{
    std::string label_text;
    uint16_t anchor_x_px = 0;
    uint16_t anchor_y_px = 0;
};

struct OfflineMapViewportResponse
{
    OfflineMapPackageStatus package_status = OfflineMapPackageStatus::PACKAGE_MISSING;
    OfflineMapViewportStatus viewport_status = OfflineMapViewportStatus::VIEW_UNAVAILABLE;
    OfflineMapOrientationMode orientation_mode = OfflineMapOrientationMode::NORTH_UP;
    OfflineMapRoadOverlayState road_overlay_state = OfflineMapRoadOverlayState::EMPTY;
    uint16_t road_overlay_width_px = 0;
    uint16_t road_overlay_height_px = 0;
    OfflineMapRoadOverlayFormat road_overlay_format = OfflineMapRoadOverlayFormat::NONE;
    std::vector<uint8_t> road_overlay_payload;
    std::vector<OfflineMapLandmark> landmarks;
};

class OfflineMapService
{
    public:
        OfflineMapService();
        ~OfflineMapService();

        OfflineMapService(const OfflineMapService &) = delete;
        OfflineMapService &operator=(const OfflineMapService &) = delete;
        OfflineMapService(OfflineMapService &&) = delete;
        OfflineMapService &operator=(OfflineMapService &&) = delete;

        static OfflineMapService& instance();

        bool isRunning() const;
        OfflineMapPackageStatus getPackageStatus() const;
        OfflineMapViewportResponse evaluateViewport(const OfflineMapViewportRequest &request) const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Navigation
