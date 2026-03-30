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

constexpr size_t kTileStoreHeaderBytes = 64;
constexpr uint16_t kGridRows = 12;
constexpr uint16_t kGridCols = 12;
constexpr uint16_t kTilePx = 256;
constexpr size_t kTileDirectoryEntryBytes = 16;
constexpr size_t kTileDirectoryEntries = static_cast<size_t>(kGridRows) * kGridCols;
constexpr size_t kTileDirectoryBytes = kTileDirectoryEntries * kTileDirectoryEntryBytes;
constexpr size_t kTilePayloadBytes = (static_cast<size_t>(kTilePx) * kTilePx) / 8u;
constexpr size_t kImplicitTilePayloadBaseOffset = kTileStoreHeaderBytes + kTileDirectoryBytes;

struct OverlayPoint
{
    float x;
    float y;
};

struct TileLookup
{
    uint16_t row = 0;
    uint16_t col = 0;
    uint16_t tile_id = 0;
};

struct TilePayloadRegion
{
    size_t payload_offset = 0;
    size_t payload_size = 0;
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

uint32_t readLe32(const uint8_t *bytes)
{
    if (bytes == nullptr)
    {
        return 0;
    }

    return static_cast<uint32_t>(bytes[0])
        | (static_cast<uint32_t>(bytes[1]) << 8)
        | (static_cast<uint32_t>(bytes[2]) << 16)
        | (static_cast<uint32_t>(bytes[3]) << 24);
}

bool readBinaryRegion(std::FILE *file,
                      const size_t offset,
                      void *buffer,
                      const size_t length)
{
    if (file == nullptr || buffer == nullptr)
    {
        return false;
    }

    if (std::fseek(file, static_cast<long>(offset), SEEK_SET) != 0)
    {
        return false;
    }

    return std::fread(buffer, 1, length, file) == length;
}

bool resolveTileLookup(const CoverageBounds &coverage_bounds,
                       const double latitude,
                       const double longitude,
                       TileLookup *lookup)
{
    if (lookup == nullptr || !coverage_bounds.contains(latitude, longitude))
    {
        return false;
    }

    const double lat_step = (coverage_bounds.north - coverage_bounds.south)
        / static_cast<double>(kGridRows);
    const double lon_step = (coverage_bounds.east - coverage_bounds.west)
        / static_cast<double>(kGridCols);
    const int row = static_cast<int>(std::floor((coverage_bounds.north - latitude) / lat_step));
    const int col = static_cast<int>(std::floor((longitude - coverage_bounds.west) / lon_step));

    if (row < 0
        || row >= static_cast<int>(kGridRows)
        || col < 0
        || col >= static_cast<int>(kGridCols))
    {
        return false;
    }

    lookup->row = static_cast<uint16_t>(row);
    lookup->col = static_cast<uint16_t>(col);
    lookup->tile_id = static_cast<uint16_t>(row * static_cast<int>(kGridCols) + col);
    return true;
}

bool resolveTilePayloadRegion(const std::string &tile_store_path,
                              const uint16_t tile_id,
                              TilePayloadRegion *region)
{
    size_t file_size = 0;
    std::FILE *file = nullptr;
    uint8_t entry[kTileDirectoryEntryBytes] = {};

    if (region == nullptr
        || tile_id >= kTileDirectoryEntries
        || !isRegularFile(tile_store_path, &file_size)
        || file_size < kImplicitTilePayloadBaseOffset)
    {
        return false;
    }

    file = std::fopen(tile_store_path.c_str(), "rb");
    if (file == nullptr)
    {
        return false;
    }

    const size_t entry_offset = kTileStoreHeaderBytes
        + (static_cast<size_t>(tile_id) * kTileDirectoryEntryBytes);
    const bool read_ok = readBinaryRegion(file, entry_offset, entry, sizeof(entry));
    (void)std::fclose(file);
    if (!read_ok)
    {
        return false;
    }

    const size_t explicit_offset = static_cast<size_t>(readLe32(entry));
    const size_t explicit_size = static_cast<size_t>(readLe32(entry + 4));
    if (explicit_offset != 0u || explicit_size != 0u)
    {
        if (explicit_offset < kImplicitTilePayloadBaseOffset
            || explicit_size != kTilePayloadBytes
            || explicit_offset > file_size
            || explicit_size > (file_size - explicit_offset))
        {
            return false;
        }

        region->payload_offset = explicit_offset;
        region->payload_size = explicit_size;
        return true;
    }

    const size_t implicit_offset = kImplicitTilePayloadBaseOffset
        + (static_cast<size_t>(tile_id) * kTilePayloadBytes);
    if (implicit_offset > file_size || kTilePayloadBytes > (file_size - implicit_offset))
    {
        return false;
    }

    region->payload_offset = implicit_offset;
    region->payload_size = kTilePayloadBytes;
    return true;
}

bool loadTilePayload(const std::string &tile_store_path,
                     const uint16_t tile_id,
                     std::vector<uint8_t> *payload)
{
    TilePayloadRegion region;
    std::FILE *file = nullptr;

    if (payload == nullptr || !resolveTilePayloadRegion(tile_store_path, tile_id, &region))
    {
        return false;
    }

    file = std::fopen(tile_store_path.c_str(), "rb");
    if (file == nullptr)
    {
        return false;
    }

    payload->assign(region.payload_size, 0u);
    const bool read_ok = readBinaryRegion(file,
                                          region.payload_offset,
                                          payload->data(),
                                          region.payload_size);
    (void)std::fclose(file);

    if (!read_ok)
    {
        payload->clear();
        return false;
    }

    return true;
}

bool readTilePixel(const std::vector<uint8_t> &tile_payload,
                   const int x,
                   const int y)
{
    if (x < 0 || y < 0 || x >= static_cast<int>(kTilePx) || y >= static_cast<int>(kTilePx))
    {
        return false;
    }

    const size_t row_bytes = computeOverlayRowBytes(kTilePx);
    const size_t byte_index = static_cast<size_t>(y) * row_bytes
        + static_cast<size_t>(x / 8);
    if (byte_index >= tile_payload.size())
    {
        return false;
    }

    return (tile_payload[byte_index] & static_cast<uint8_t>(1u << (x % 8))) != 0;
}

bool buildPackageBackedRoadOverlay(const std::string &tile_store_path,
                                   const CoverageBounds &coverage_bounds,
                                   const Navigation::OfflineMapViewportRequest &request,
                                   const Navigation::OfflineMapOrientationMode orientation_mode,
                                   std::vector<uint8_t> *payload)
{
    TileLookup lookup;
    std::vector<uint8_t> tile_payload;

    if (payload == nullptr
        || request.viewport_width_px == 0
        || request.viewport_height_px == 0
        || !resolveTileLookup(coverage_bounds,
                              request.center_lat_wgs84,
                              request.center_lon_wgs84,
                              &lookup)
        || !loadTilePayload(tile_store_path, lookup.tile_id, &tile_payload)
        || tile_payload.size() != kTilePayloadBytes)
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
    const OverlayPoint pivot = {width * 0.5f, height * 0.5f};
    const float inverse_rotation_rad = orientation_mode == Navigation::OfflineMapOrientationMode::HEADING_UP
        ? request.heading_deg * (kPi / 180.0f)
        : 0.0f;

    for (uint16_t y = 0; y < request.viewport_height_px; ++y)
    {
        for (uint16_t x = 0; x < request.viewport_width_px; ++x)
        {
            OverlayPoint sample_point = {
                static_cast<float>(x) + 0.5f,
                static_cast<float>(y) + 0.5f,
            };

            if (orientation_mode == Navigation::OfflineMapOrientationMode::HEADING_UP)
            {
                sample_point = rotateOverlayPoint(sample_point, pivot, inverse_rotation_rad);
            }

            const int tile_x = static_cast<int>(
                std::floor((sample_point.x * static_cast<float>(kTilePx)) / width));
            const int tile_y = static_cast<int>(
                std::floor((sample_point.y * static_cast<float>(kTilePx)) / height));

            if (readTilePixel(tile_payload, tile_x, tile_y))
            {
                setOverlayPixel(request.viewport_width_px,
                                request.viewport_height_px,
                                payload,
                                x,
                                y);
            }
        }
    }

    return true;
}

bool payloadHasVisibleRoads(const std::vector<uint8_t> &payload)
{
    return std::any_of(payload.begin(), payload.end(), [](const uint8_t value) {
        return value != 0u;
    });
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
            std::string package_root;
            bool running = false;

            {
                std::lock_guard<std::mutex> lock(mutex_);
                package_status = package_status_;
                coverage_bounds = coverage_bounds_;
                package_root = package_root_;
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

            const std::string tile_store_path = joinPath(package_root, kTileStoreFilename);
            if (!buildPackageBackedRoadOverlay(tile_store_path,
                                               coverage_bounds,
                                               request,
                                               response.orientation_mode,
                                               &response.road_overlay_payload))
            {
                markPackageCorrupt();
                return buildUnavailableViewportResponse(OfflineMapPackageStatus::PACKAGE_CORRUPT);
            }

            if (payloadHasVisibleRoads(response.road_overlay_payload))
            {
                response.road_overlay_state = OfflineMapRoadOverlayState::READY;
                response.road_overlay_width_px = request.viewport_width_px;
                response.road_overlay_height_px = request.viewport_height_px;
                response.road_overlay_format = OfflineMapRoadOverlayFormat::BITMAP_1BPP_VIEW;
            }
            else
            {
                response.road_overlay_payload.clear();
            }

            return response;
        }

        void markPackageCorrupt() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            package_status_ = OfflineMapPackageStatus::PACKAGE_CORRUPT;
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
        mutable OfflineMapPackageStatus package_status_;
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
