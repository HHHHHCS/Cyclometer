#include "navigation/offline_map_service.h"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <utility>

#include "storage.h"

#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kOfflineMapLogTag[] = "off_map";
constexpr char kPackageDirectoryName[] = "YHMAP";
constexpr char kManifestFilename[] = "MANIFEST.JSN";
constexpr char kTileStoreFilename[] = "TILES.BIN";
constexpr char kLandmarkStoreFilename[] = "LMARK.BIN";
constexpr size_t kMaxManifestBytes = 4096;
constexpr size_t kBinarySanityReadBytes = 64;
constexpr size_t kMinimumBinaryStoreBytes = 64 + (144 * 16);
constexpr double kExpectedNorthLat = 30.3400;
constexpr double kExpectedSouthLat = 30.2320;
constexpr double kExpectedWestLon = 119.9300;
constexpr double kExpectedEastLon = 120.0548;
constexpr double kExpectedDoubleTolerance = 0.0001;
constexpr float kPi = 3.14159265358979323846f;

struct CoverageBounds
{
    double north = 0.0;
    double south = 0.0;
    double west = 0.0;
    double east = 0.0;

    bool isValid() const
    {
        return std::isfinite(north)
            && std::isfinite(south)
            && std::isfinite(west)
            && std::isfinite(east)
            && south < north
            && west < east;
    }

    bool contains(const double latitude,
                  const double longitude) const
    {
        return isValid()
            && latitude > south
            && latitude <= north
            && longitude >= west
            && longitude < east;
    }
};

struct OverlayPoint
{
    float x;
    float y;
};

struct OverlaySegment
{
    OverlayPoint start;
    OverlayPoint end;
};

std::string normalizeDirectoryPath(std::string path)
{
    while (path.size() > 1 && path.back() == '/')
    {
        path.pop_back();
    }

    return path;
}

std::string joinPath(const std::string &base_path, const char *leaf_name)
{
    if (base_path.empty())
    {
        return std::string();
    }

    return normalizeDirectoryPath(base_path) + "/" + leaf_name;
}

bool getPathInfo(const std::string &path, struct stat *info)
{
    if (info == nullptr)
    {
        return false;
    }

    return ::stat(path.c_str(), info) == 0;
}

bool isDirectory(const std::string &path)
{
    struct stat info = {};

    return getPathInfo(path, &info) && S_ISDIR(info.st_mode);
}

bool isRegularFile(const std::string &path, size_t *file_size)
{
    struct stat info = {};

    if (!getPathInfo(path, &info) || !S_ISREG(info.st_mode) || info.st_size < 0)
    {
        return false;
    }

    if (file_size != nullptr)
    {
        *file_size = static_cast<size_t>(info.st_size);
    }

    return true;
}

bool readTextFile(const std::string &path, const size_t max_bytes, std::string *content)
{
    size_t file_size = 0;
    std::FILE *file = nullptr;

    if (content == nullptr || !isRegularFile(path, &file_size) || file_size == 0 || file_size > max_bytes)
    {
        return false;
    }

    file = std::fopen(path.c_str(), "rb");
    if (file == nullptr)
    {
        return false;
    }

    content->assign(file_size, '\0');
    const size_t read_count = std::fread(content->data(), 1, file_size, file);
    const bool read_ok = read_count == file_size;
    (void)std::fclose(file);

    if (!read_ok)
    {
        content->clear();
        return false;
    }

    return true;
}

size_t computeOverlayRowBytes(const uint16_t width_px)
{
    return (static_cast<size_t>(width_px) + 7u) / 8u;
}

void setOverlayPixel(const uint16_t width_px,
                     const uint16_t height_px,
                     std::vector<uint8_t> *payload,
                     const int x,
                     const int y)
{
    if (payload == nullptr
        || x < 0
        || y < 0
        || x >= static_cast<int>(width_px)
        || y >= static_cast<int>(height_px))
    {
        return;
    }

    const size_t row_bytes = computeOverlayRowBytes(width_px);
    const size_t byte_index = static_cast<size_t>(y) * row_bytes
        + static_cast<size_t>(x / 8);
    if (byte_index >= payload->size())
    {
        return;
    }

    (*payload)[byte_index] = static_cast<uint8_t>(
        (*payload)[byte_index] | static_cast<uint8_t>(1u << (x % 8)));
}

void drawOverlayPoint(const uint16_t width_px,
                      const uint16_t height_px,
                      std::vector<uint8_t> *payload,
                      const int x,
                      const int y,
                      const int thickness)
{
    const int half = thickness / 2;

    for (int dy = -half; dy <= half; ++dy)
    {
        for (int dx = -half; dx <= half; ++dx)
        {
            setOverlayPixel(width_px, height_px, payload, x + dx, y + dy);
        }
    }
}

void drawOverlayLine(const uint16_t width_px,
                     const uint16_t height_px,
                     std::vector<uint8_t> *payload,
                     int x0,
                     int y0,
                     const int x1,
                     const int y1,
                     const int thickness)
{
    const int dx = std::abs(x1 - x0);
    const int sx = x0 < x1 ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (true)
    {
        drawOverlayPoint(width_px, height_px, payload, x0, y0, thickness);
        if (x0 == x1 && y0 == y1)
        {
            break;
        }

        const int err_twice = err * 2;
        if (err_twice >= dy)
        {
            err += dy;
            x0 += sx;
        }

        if (err_twice <= dx)
        {
            err += dx;
            y0 += sy;
        }
    }
}

OverlayPoint rotateOverlayPoint(const OverlayPoint &point,
                                const OverlayPoint &pivot,
                                const float angle_rad)
{
    const float translated_x = point.x - pivot.x;
    const float translated_y = point.y - pivot.y;
    const float cos_angle = std::cos(angle_rad);
    const float sin_angle = std::sin(angle_rad);

    return OverlayPoint{
        pivot.x + translated_x * cos_angle - translated_y * sin_angle,
        pivot.y + translated_x * sin_angle + translated_y * cos_angle,
    };
}

OverlaySegment rotateOverlaySegment(const OverlaySegment &segment,
                                    const OverlayPoint &pivot,
                                    const float angle_rad)
{
    return OverlaySegment{
        rotateOverlayPoint(segment.start, pivot, angle_rad),
        rotateOverlayPoint(segment.end, pivot, angle_rad),
    };
}

Navigation::OfflineMapViewportResponse buildUnavailableViewportResponse(
    const Navigation::OfflineMapPackageStatus package_status)
{
    Navigation::OfflineMapViewportResponse response;
    response.package_status = package_status;
    response.viewport_status = Navigation::OfflineMapViewportStatus::VIEW_UNAVAILABLE;
    response.orientation_mode = Navigation::OfflineMapOrientationMode::NORTH_UP;
    response.road_overlay_state = Navigation::OfflineMapRoadOverlayState::EMPTY;
    response.road_overlay_format = Navigation::OfflineMapRoadOverlayFormat::NONE;
    return response;
}

bool isFiniteCoordinate(const double value)
{
    return std::isfinite(value);
}

bool locateJsonValue(const std::string &json, const char *key, size_t *value_pos)
{
    const std::string key_token = std::string("\"") + key + "\"";
    size_t key_pos;
    size_t colon_pos;
    size_t pos;

    if (value_pos == nullptr)
    {
        return false;
    }

    key_pos = json.find(key_token);
    if (key_pos == std::string::npos)
    {
        return false;
    }

    colon_pos = json.find(':', key_pos + key_token.size());
    if (colon_pos == std::string::npos)
    {
        return false;
    }

    pos = colon_pos + 1;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos])) != 0)
    {
        ++pos;
    }

    if (pos >= json.size())
    {
        return false;
    }

    *value_pos = pos;
    return true;
}

bool looksLikeJsonObject(const std::string &json)
{
    size_t start = 0;
    size_t end = json.size();

    while (start < json.size() && std::isspace(static_cast<unsigned char>(json[start])) != 0)
    {
        ++start;
    }

    while (end > start && std::isspace(static_cast<unsigned char>(json[end - 1])) != 0)
    {
        --end;
    }

    return start < end && json[start] == '{' && json[end - 1] == '}';
}

bool extractJsonStringValue(const std::string &json,
                            const char *key,
                            std::string *value)
{
    size_t value_pos = 0;
    std::string parsed_value;

    if (value == nullptr || !locateJsonValue(json, key, &value_pos) || json[value_pos] != '"')
    {
        return false;
    }

    ++value_pos;
    while (value_pos < json.size())
    {
        const char ch = json[value_pos];
        if (ch == '"')
        {
            *value = parsed_value;
            return true;
        }

        if (ch == '\\')
        {
            ++value_pos;
            if (value_pos >= json.size())
            {
                return false;
            }
        }

        parsed_value.push_back(json[value_pos]);
        ++value_pos;
    }

    return false;
}

bool extractJsonIntegerValue(const std::string &json,
                             const char *key,
                             int *value)
{
    size_t value_pos = 0;
    int sign = 1;
    int parsed_value = 0;
    size_t digits_start;

    if (value == nullptr || !locateJsonValue(json, key, &value_pos))
    {
        return false;
    }

    if (json[value_pos] == '-')
    {
        sign = -1;
        ++value_pos;
    }

    digits_start = value_pos;
    while (value_pos < json.size() && std::isdigit(static_cast<unsigned char>(json[value_pos])) != 0)
    {
        parsed_value = (parsed_value * 10) + (json[value_pos] - '0');
        ++value_pos;
    }

    if (digits_start == value_pos)
    {
        return false;
    }

    *value = parsed_value * sign;
    return true;
}

bool extractJsonDoubleValue(const std::string &json,
                            const char *key,
                            double *value)
{
    size_t value_pos = 0;
    char *parse_end = nullptr;
    errno = 0;

    if (value == nullptr || !locateJsonValue(json, key, &value_pos))
    {
        return false;
    }

    const char *parse_start = json.c_str() + value_pos;
    const double parsed_value = std::strtod(parse_start, &parse_end);
    if (parse_start == parse_end || errno == ERANGE || !std::isfinite(parsed_value))
    {
        return false;
    }

    *value = parsed_value;
    return true;
}

bool hasJsonKey(const std::string &json, const char *key)
{
    const std::string key_token = std::string("\"") + key + "\"";
    return json.find(key_token) != std::string::npos;
}

bool hasRequiredBboxKeys(const std::string &json)
{
    return hasJsonKey(json, "bbox_wgs84")
        && hasJsonKey(json, "north")
        && hasJsonKey(json, "south")
        && hasJsonKey(json, "west")
        && hasJsonKey(json, "east");
}

bool isExpectedJsonStringValue(const std::string &json,
                               const char *key,
                               const char *expected_value)
{
    std::string parsed_value;

    return extractJsonStringValue(json, key, &parsed_value)
        && parsed_value == expected_value;
}

bool isExpectedJsonIntegerValue(const std::string &json,
                                const char *key,
                                const int expected_value)
{
    int parsed_value = 0;

    return extractJsonIntegerValue(json, key, &parsed_value)
        && parsed_value == expected_value;
}

bool isExpectedJsonDoubleValue(const std::string &json,
                               const char *key,
                               const double expected_value)
{
    double parsed_value = 0.0;

    return extractJsonDoubleValue(json, key, &parsed_value)
        && std::fabs(parsed_value - expected_value) <= kExpectedDoubleTolerance;
}

bool extractCoverageBounds(const std::string &json,
                          CoverageBounds *bounds)
{
    if (bounds == nullptr)
    {
        return false;
    }

    return extractJsonDoubleValue(json, "north", &bounds->north)
        && extractJsonDoubleValue(json, "south", &bounds->south)
        && extractJsonDoubleValue(json, "west", &bounds->west)
        && extractJsonDoubleValue(json, "east", &bounds->east)
        && bounds->isValid();
}

bool validateManifest(const std::string &manifest_content,
                      const std::string &expected_storage_root,
                      CoverageBounds *coverage_bounds)
{
    std::string package_rev;
    std::string storage_root;
    CoverageBounds parsed_bounds;

    if (!looksLikeJsonObject(manifest_content)
        || !extractJsonStringValue(manifest_content, "package_rev", &package_rev)
        || package_rev.empty()
        || !extractJsonStringValue(manifest_content, "storage_root", &storage_root)
        || !extractCoverageBounds(manifest_content, &parsed_bounds))
    {
        return false;
    }

    storage_root = normalizeDirectoryPath(storage_root);

    const bool valid = isExpectedJsonIntegerValue(manifest_content, "schema_ver", 1)
        && isExpectedJsonStringValue(manifest_content, "region_id", "YH_PILOT")
        && isExpectedJsonStringValue(manifest_content, "package_id", "YHMAP01")
        && storage_root == normalizeDirectoryPath(expected_storage_root)
        && isExpectedJsonStringValue(manifest_content, "coord_ref", "WGS84")
        && isExpectedJsonStringValue(manifest_content, "resolution_id", "R1")
        && isExpectedJsonStringValue(manifest_content, "grid_origin", "NW")
        && hasRequiredBboxKeys(manifest_content)
        && isExpectedJsonDoubleValue(manifest_content, "north", kExpectedNorthLat)
        && isExpectedJsonDoubleValue(manifest_content, "south", kExpectedSouthLat)
        && isExpectedJsonDoubleValue(manifest_content, "west", kExpectedWestLon)
        && isExpectedJsonDoubleValue(manifest_content, "east", kExpectedEastLon)
        && isExpectedJsonIntegerValue(manifest_content, "grid_rows", 12)
        && isExpectedJsonIntegerValue(manifest_content, "grid_cols", 12)
        && isExpectedJsonIntegerValue(manifest_content, "tile_px", 256)
        && isExpectedJsonStringValue(manifest_content, "tile_index_order", "ROW_MAJOR")
        && isExpectedJsonStringValue(manifest_content, "tile_store", kTileStoreFilename)
        && isExpectedJsonStringValue(manifest_content, "tile_store_fmt", "1BPP_TILESET_V1")
        && isExpectedJsonStringValue(manifest_content, "landmark_bucket_key", "TILE_ID")
        && isExpectedJsonStringValue(manifest_content, "landmark_store", kLandmarkStoreFilename)
        && isExpectedJsonStringValue(manifest_content, "landmark_store_fmt", "LANDMARK_V1")
        && isExpectedJsonStringValue(manifest_content, "data_orientation", "NORTH_UP")
        && isExpectedJsonStringValue(manifest_content, "orientation_owner", "RENDERER")
        && isExpectedJsonStringValue(manifest_content, "heading_fallback", "NORTH_UP");

    if (valid && coverage_bounds != nullptr)
    {
        *coverage_bounds = parsed_bounds;
    }

    return valid;
}

bool passesBinaryStoreSanity(const std::string &path)
{
    size_t file_size = 0;
    unsigned char buffer[kBinarySanityReadBytes] = {};
    std::FILE *file = nullptr;

    if (!isRegularFile(path, &file_size) || file_size < kMinimumBinaryStoreBytes)
    {
        return false;
    }

    file = std::fopen(path.c_str(), "rb");
    if (file == nullptr)
    {
        return false;
    }

    const size_t read_count = std::fread(buffer, 1, sizeof(buffer), file);
    (void)std::fclose(file);
    return read_count == sizeof(buffer);
}

bool buildSyntheticRoadOverlay(const CoverageBounds &coverage_bounds,
                               const Navigation::OfflineMapViewportRequest &request,
                               const Navigation::OfflineMapOrientationMode orientation_mode,
                               std::vector<uint8_t> *payload)
{
    if (payload == nullptr
        || !coverage_bounds.isValid()
        || request.viewport_width_px == 0
        || request.viewport_height_px == 0)
    {
        return false;
    }

    const size_t row_bytes = computeOverlayRowBytes(request.viewport_width_px);
    payload->assign(row_bytes * request.viewport_height_px, 0u);

    if (payload->empty())
    {
        return false;
    }

    const float width = static_cast<float>(request.viewport_width_px);
    const float height = static_cast<float>(request.viewport_height_px);
    const float pivot_x = width * 0.5f;
    const float pivot_y = height * 0.5f;
    const float usable_margin = std::max(4.0f, std::min(width, height) * 0.08f);
    const double lon_span = coverage_bounds.east - coverage_bounds.west;
    const double lat_span = coverage_bounds.north - coverage_bounds.south;
    const float normalized_x = static_cast<float>(
        (request.center_lon_wgs84 - coverage_bounds.west) / lon_span);
    const float normalized_y = static_cast<float>(
        (coverage_bounds.north - request.center_lat_wgs84) / lat_span);
    const float x_bias = (normalized_x - 0.5f) * width * 0.18f;
    const float y_bias = (normalized_y - 0.5f) * height * 0.18f;
    const float lane_offset_x = (normalized_y - 0.5f) * width * 0.12f;
    const float lane_offset_y = (normalized_x - 0.5f) * height * 0.12f;
    const OverlayPoint pivot = {pivot_x, pivot_y};
    const float rotation_rad = orientation_mode == Navigation::OfflineMapOrientationMode::HEADING_UP
        ? -request.heading_deg * (kPi / 180.0f)
        : 0.0f;

    OverlaySegment segments[] = {
        {{usable_margin, pivot_y + y_bias}, {width - usable_margin, pivot_y + y_bias}},
        {{pivot_x + x_bias, usable_margin}, {pivot_x + x_bias, height - usable_margin}},
        {{usable_margin, height * 0.72f + lane_offset_y},
         {width * 0.38f + x_bias, height * 0.30f - lane_offset_y}},
        {{width * 0.62f - x_bias, height * 0.28f + lane_offset_y},
         {width - usable_margin, usable_margin + lane_offset_y}},
        {{width * 0.18f + lane_offset_x, height - usable_margin},
         {width * 0.52f - lane_offset_x, height * 0.62f + y_bias}},
    };

    for (OverlaySegment &segment : segments)
    {
        if (orientation_mode == Navigation::OfflineMapOrientationMode::HEADING_UP)
        {
            segment = rotateOverlaySegment(segment, pivot, rotation_rad);
        }

        drawOverlayLine(request.viewport_width_px,
                        request.viewport_height_px,
                        payload,
                        static_cast<int>(std::lround(segment.start.x)),
                        static_cast<int>(std::lround(segment.start.y)),
                        static_cast<int>(std::lround(segment.end.x)),
                        static_cast<int>(std::lround(segment.end.y)),
                        3);
    }

    return true;
}

const char *toStatusString(const Navigation::OfflineMapPackageStatus status)
{
    switch (status)
    {
        case Navigation::OfflineMapPackageStatus::READY:
        {
            return "READY";
        }
        case Navigation::OfflineMapPackageStatus::PACKAGE_MISSING:
        {
            return "PACKAGE_MISSING";
        }
        case Navigation::OfflineMapPackageStatus::PACKAGE_INVALID:
        {
            return "PACKAGE_INVALID";
        }
        case Navigation::OfflineMapPackageStatus::PACKAGE_CORRUPT:
        {
            return "PACKAGE_CORRUPT";
        }
        default:
        {
            return "UNKNOWN";
        }
    }
}
}  // namespace

namespace Navigation
{
class OfflineMapService::Impl
{
    public:
        Impl()
            : mutex_()
            , running_(false)
            , package_status_(OfflineMapPackageStatus::PACKAGE_MISSING)
            , coverage_bounds_()
            , package_root_()
        {
            const char *base_path = nullptr;

            if (storage_dev_get_base_path(STORAGE_DEV_0, &base_path) != 0
                || base_path == nullptr
                || base_path[0] == '\0')
            {
                PLATFORM_LOGE(kOfflineMapLogTag, "Failed to resolve storage base path.");
                return;
            }

            package_root_ = joinPath(base_path, kPackageDirectoryName);
            package_status_ = discoverPackageLocked(&coverage_bounds_);
            running_ = true;

            PLATFORM_LOGI(kOfflineMapLogTag,
                          "Offline map service started with package status=%s.",
                          toStatusString(package_status_));
        }

        bool isRunning() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return running_;
        }

        OfflineMapPackageStatus getPackageStatus() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return package_status_;
        }

        OfflineMapViewportResponse evaluateViewport(const OfflineMapViewportRequest &request) const
        {
            OfflineMapPackageStatus package_status = OfflineMapPackageStatus::PACKAGE_MISSING;
            CoverageBounds coverage_bounds;
            bool running = false;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                package_status = package_status_;
                coverage_bounds = coverage_bounds_;
                running = running_;
            }

            OfflineMapViewportResponse response = buildUnavailableViewportResponse(package_status);
            if (!running
                || package_status != OfflineMapPackageStatus::READY
                || !coverage_bounds.isValid()
                || request.viewport_width_px == 0
                || request.viewport_height_px == 0
                || !isFiniteCoordinate(request.center_lat_wgs84)
                || !isFiniteCoordinate(request.center_lon_wgs84))
            {
                return response;
            }

            if (!coverage_bounds.contains(request.center_lat_wgs84, request.center_lon_wgs84))
            {
                response.viewport_status = OfflineMapViewportStatus::OUT_OF_COVERAGE;
                return response;
            }

            response.viewport_status = OfflineMapViewportStatus::VIEW_READY;
            response.orientation_mode = request.heading_valid
                ? OfflineMapOrientationMode::HEADING_UP
                : OfflineMapOrientationMode::NORTH_UP;
            response.road_overlay_width_px = request.viewport_width_px;
            response.road_overlay_height_px = request.viewport_height_px;

            if (buildSyntheticRoadOverlay(coverage_bounds,
                                          request,
                                          response.orientation_mode,
                                          &response.road_overlay_payload))
            {
                response.road_overlay_state = OfflineMapRoadOverlayState::READY;
                response.road_overlay_format = OfflineMapRoadOverlayFormat::BITMAP_1BPP_VIEW;
            }
            else
            {
                response.road_overlay_width_px = 0;
                response.road_overlay_height_px = 0;
            }

            return response;
        }

    private:
        OfflineMapPackageStatus discoverPackageLocked(CoverageBounds *coverage_bounds) const
        {
            const std::string manifest_path = joinPath(package_root_, kManifestFilename);
            const std::string tile_store_path = joinPath(package_root_, kTileStoreFilename);
            const std::string landmark_store_path = joinPath(package_root_, kLandmarkStoreFilename);
            std::string manifest_content;

            if (coverage_bounds != nullptr)
            {
                *coverage_bounds = CoverageBounds{};
            }

            if (!isDirectory(package_root_)
                || !isRegularFile(manifest_path, nullptr)
                || !isRegularFile(tile_store_path, nullptr)
                || !isRegularFile(landmark_store_path, nullptr))
            {
                return OfflineMapPackageStatus::PACKAGE_MISSING;
            }

            if (!readTextFile(manifest_path, kMaxManifestBytes, &manifest_content)
                || !validateManifest(manifest_content, package_root_, coverage_bounds))
            {
                return OfflineMapPackageStatus::PACKAGE_INVALID;
            }

            if (!passesBinaryStoreSanity(tile_store_path)
                || !passesBinaryStoreSanity(landmark_store_path))
            {
                return OfflineMapPackageStatus::PACKAGE_CORRUPT;
            }

            return OfflineMapPackageStatus::READY;
        }

    private:
        mutable std::mutex mutex_;
        bool running_;
        OfflineMapPackageStatus package_status_;
        CoverageBounds coverage_bounds_;
        std::string package_root_;
};

OfflineMapService::OfflineMapService()
    : impl_(std::make_unique<Impl>())
{
}

OfflineMapService::~OfflineMapService() = default;

OfflineMapService& OfflineMapService::instance()
{
    static OfflineMapService service;
    return service;
}

bool OfflineMapService::isRunning() const
{
    return impl_ ? impl_->isRunning() : false;
}

OfflineMapPackageStatus OfflineMapService::getPackageStatus() const
{
    return impl_ ? impl_->getPackageStatus() : OfflineMapPackageStatus::PACKAGE_MISSING;
}

OfflineMapViewportResponse OfflineMapService::evaluateViewport(
    const OfflineMapViewportRequest &request) const
{
    return impl_ ? impl_->evaluateViewport(request)
                 : buildUnavailableViewportResponse(OfflineMapPackageStatus::PACKAGE_MISSING);
}
}  // namespace Navigation
