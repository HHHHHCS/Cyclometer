#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "navigation/offline_map_service.h"
#include "storage.h"

namespace fs = std::filesystem;

namespace
{
constexpr size_t kTileStoreHeaderBytes = 64;
constexpr size_t kTileDirectoryEntryBytes = 16;
constexpr size_t kGridRows = 12;
constexpr size_t kGridCols = 12;
constexpr size_t kTileDirectoryEntries = kGridRows * kGridCols;
constexpr size_t kTilePayloadBytes = (256u * 256u) / 8u;
constexpr size_t kImplicitTilePayloadBaseOffset = kTileStoreHeaderBytes
    + (kTileDirectoryEntries * kTileDirectoryEntryBytes);
constexpr uint16_t kTargetTileId = 65;
constexpr size_t kTargetTilePayloadOffset = kImplicitTilePayloadBaseOffset
    + (static_cast<size_t>(kTargetTileId) * kTilePayloadBytes);
constexpr double kFixtureLat = 30.2940;
constexpr double kFixtureLon = 119.9860;
constexpr double kOutOfCoverageLon = 120.0600;
constexpr uint16_t kViewportPx = 256;
constexpr float kHeadingUpDeg = 90.0f;

struct PixelPoint
{
    int x;
    int y;
};

enum class TileStoreMode : uint8_t
{
    VALID = 0,
    RUNTIME_CORRUPT,
};

std::string g_storage_base_path;

constexpr std::array<PixelPoint, 6> kLitPoints = {{
    {11, 7},
    {173, 51},
    {33, 201},
    {220, 129},
    {80, 118},
    {147, 208},
}};

constexpr std::array<PixelPoint, 4> kDarkPoints = {{
    {0, 0},
    {12, 7},
    {174, 51},
    {146, 208},
}};

size_t rowBytesFor(const uint16_t width_px)
{
    return (static_cast<size_t>(width_px) + 7u) / 8u;
}

void expect(const bool condition, const std::string &message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

void writeLe32(std::vector<uint8_t> *bytes, const size_t offset, const uint32_t value)
{
    expect(bytes != nullptr, "writeLe32 bytes buffer must exist");
    expect(offset + 4u <= bytes->size(), "writeLe32 offset must fit inside target buffer");

    (*bytes)[offset + 0] = static_cast<uint8_t>(value & 0xffu);
    (*bytes)[offset + 1] = static_cast<uint8_t>((value >> 8) & 0xffu);
    (*bytes)[offset + 2] = static_cast<uint8_t>((value >> 16) & 0xffu);
    (*bytes)[offset + 3] = static_cast<uint8_t>((value >> 24) & 0xffu);
}

void setBitmapPixel(std::vector<uint8_t> *payload,
                    const uint16_t width_px,
                    const PixelPoint point)
{
    expect(payload != nullptr, "payload buffer must exist");
    expect(point.x >= 0 && point.y >= 0, "pixel coordinates must be non-negative");
    expect(point.x < static_cast<int>(width_px) && point.y < static_cast<int>(width_px),
           "pixel coordinates must fit inside square bitmap");

    const size_t row_bytes = rowBytesFor(width_px);
    const size_t byte_index = static_cast<size_t>(point.y) * row_bytes
        + static_cast<size_t>(point.x / 8);
    (*payload)[byte_index] = static_cast<uint8_t>((*payload)[byte_index]
                                                  | static_cast<uint8_t>(1u << (point.x % 8)));
}

bool readBitmapPixel(const std::vector<uint8_t> &payload,
                     const uint16_t width_px,
                     const PixelPoint point)
{
    const size_t row_bytes = rowBytesFor(width_px);
    const size_t byte_index = static_cast<size_t>(point.y) * row_bytes
        + static_cast<size_t>(point.x / 8);
    return (payload.at(byte_index) & static_cast<uint8_t>(1u << (point.x % 8))) != 0u;
}

std::vector<uint8_t> makeAsymmetricTilePayload()
{
    std::vector<uint8_t> payload(kTilePayloadBytes, 0u);

    for (const PixelPoint point : kLitPoints)
    {
        setBitmapPixel(&payload, kViewportPx, point);
    }

    return payload;
}

void writeBinaryFile(const fs::path &path, const std::vector<uint8_t> &bytes)
{
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    expect(out.good(), "failed to open binary output: " + path.string());
    out.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    expect(out.good(), "failed to write binary output: " + path.string());
}

void writeTextFile(const fs::path &path, const std::string &text)
{
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    expect(out.good(), "failed to open text output: " + path.string());
    out << text;
    expect(out.good(), "failed to write text output: " + path.string());
}

std::string buildManifestJson(const std::string &storage_root)
{
    return std::string("{\n")
        + "  \"schema_ver\": 1,\n"
        + "  \"package_rev\": \"fixture-r1\",\n"
        + "  \"region_id\": \"YH_PILOT\",\n"
        + "  \"package_id\": \"YHMAP01\",\n"
        + "  \"storage_root\": \"" + storage_root + "\",\n"
        + "  \"coord_ref\": \"WGS84\",\n"
        + "  \"resolution_id\": \"R1\",\n"
        + "  \"grid_origin\": \"NW\",\n"
        + "  \"bbox_wgs84\": {\n"
        + "    \"north\": 30.3400,\n"
        + "    \"south\": 30.2320,\n"
        + "    \"west\": 119.9300,\n"
        + "    \"east\": 120.0548\n"
        + "  },\n"
        + "  \"north\": 30.3400,\n"
        + "  \"south\": 30.2320,\n"
        + "  \"west\": 119.9300,\n"
        + "  \"east\": 120.0548,\n"
        + "  \"grid_rows\": 12,\n"
        + "  \"grid_cols\": 12,\n"
        + "  \"tile_px\": 256,\n"
        + "  \"tile_index_order\": \"ROW_MAJOR\",\n"
        + "  \"tile_store\": \"TILES.BIN\",\n"
        + "  \"tile_store_fmt\": \"1BPP_TILESET_V1\",\n"
        + "  \"landmark_bucket_key\": \"TILE_ID\",\n"
        + "  \"landmark_store\": \"LMARK.BIN\",\n"
        + "  \"landmark_store_fmt\": \"LANDMARK_V1\",\n"
        + "  \"data_orientation\": \"NORTH_UP\",\n"
        + "  \"orientation_owner\": \"RENDERER\",\n"
        + "  \"heading_fallback\": \"NORTH_UP\"\n"
        + "}\n";
}

std::vector<uint8_t> buildTileStore(const TileStoreMode mode,
                                    const std::vector<uint8_t> &tile_payload)
{
    if (mode == TileStoreMode::VALID)
    {
        std::vector<uint8_t> tile_store(kTargetTilePayloadOffset + kTilePayloadBytes, 0u);
        const size_t directory_entry_offset = kTileStoreHeaderBytes
            + (static_cast<size_t>(kTargetTileId) * kTileDirectoryEntryBytes);

        writeLe32(&tile_store, directory_entry_offset + 0u, static_cast<uint32_t>(kTargetTilePayloadOffset));
        writeLe32(&tile_store, directory_entry_offset + 4u, static_cast<uint32_t>(kTilePayloadBytes));
        std::copy(tile_payload.begin(),
                  tile_payload.end(),
                  tile_store.begin() + static_cast<std::ptrdiff_t>(kTargetTilePayloadOffset));
        return tile_store;
    }

    std::vector<uint8_t> tile_store(kImplicitTilePayloadBaseOffset, 0u);
    const size_t directory_entry_offset = kTileStoreHeaderBytes
        + (static_cast<size_t>(kTargetTileId) * kTileDirectoryEntryBytes);
    writeLe32(&tile_store, directory_entry_offset + 0u, static_cast<uint32_t>(kImplicitTilePayloadBaseOffset));
    writeLe32(&tile_store, directory_entry_offset + 4u, static_cast<uint32_t>(kTilePayloadBytes));
    return tile_store;
}

struct FixturePackage
{
    fs::path root_dir;
    fs::path package_dir;
    std::vector<uint8_t> tile_payload;

    explicit FixturePackage(const TileStoreMode mode)
        : root_dir()
        , package_dir()
        , tile_payload(makeAsymmetricTilePayload())
    {
        char path_template[] = "/tmp/mapsw1b-fixture-XXXXXX";
        char *created_dir = ::mkdtemp(path_template);
        expect(created_dir != nullptr, "mkdtemp failed");

        root_dir = fs::path(created_dir);
        package_dir = root_dir / "YHMAP";
        fs::create_directories(package_dir);

        const std::vector<uint8_t> tile_store = buildTileStore(mode, tile_payload);
        const std::vector<uint8_t> landmark_store(kImplicitTilePayloadBaseOffset, 0u);

        writeTextFile(package_dir / "MANIFEST.JSN", buildManifestJson(package_dir.string()));
        writeBinaryFile(package_dir / "TILES.BIN", tile_store);
        writeBinaryFile(package_dir / "LMARK.BIN", landmark_store);
    }

    ~FixturePackage()
    {
        std::error_code ec;
        fs::remove_all(root_dir, ec);
    }
};

Navigation::OfflineMapViewportRequest makeInCoverageRequest()
{
    Navigation::OfflineMapViewportRequest request;
    request.center_lat_wgs84 = kFixtureLat;
    request.center_lon_wgs84 = kFixtureLon;
    request.viewport_width_px = kViewportPx;
    request.viewport_height_px = kViewportPx;
    request.heading_valid = false;
    request.heading_deg = 0.0f;
    return request;
}

void assertReadyRoadOverlay(const Navigation::OfflineMapViewportResponse &response,
                            const Navigation::OfflineMapOrientationMode orientation_mode,
                            const char *label)
{
    expect(response.package_status == Navigation::OfflineMapPackageStatus::READY,
           std::string(label) + ": package status must stay READY");
    expect(response.viewport_status == Navigation::OfflineMapViewportStatus::VIEW_READY,
           std::string(label) + ": viewport must be VIEW_READY");
    expect(response.orientation_mode == orientation_mode,
           std::string(label) + ": orientation mode mismatch");
    expect(response.road_overlay_state == Navigation::OfflineMapRoadOverlayState::READY,
           std::string(label) + ": road overlay must be READY");
    expect(response.road_overlay_format == Navigation::OfflineMapRoadOverlayFormat::BITMAP_1BPP_VIEW,
           std::string(label) + ": overlay format must remain 1BPP view bitmap");
    expect(response.road_overlay_width_px == kViewportPx,
           std::string(label) + ": overlay width must match request");
    expect(response.road_overlay_height_px == kViewportPx,
           std::string(label) + ": overlay height must match request");
    expect(!response.road_overlay_payload.empty(),
           std::string(label) + ": payload must be non-empty");
}

void assertNorthUpBaseline(const Navigation::OfflineMapViewportResponse &response,
                           const std::vector<uint8_t> &expected_payload)
{
    assertReadyRoadOverlay(response, Navigation::OfflineMapOrientationMode::NORTH_UP, "north-up baseline");
    expect(response.road_overlay_payload == expected_payload,
           "north-up baseline: payload must match fixture tile exactly");

    for (const PixelPoint point : kLitPoints)
    {
        expect(readBitmapPixel(response.road_overlay_payload, kViewportPx, point),
               "north-up baseline: expected lit sample missing");
    }

    for (const PixelPoint point : kDarkPoints)
    {
        expect(!readBitmapPixel(response.road_overlay_payload, kViewportPx, point),
               "north-up baseline: expected dark sample unexpectedly lit");
    }
}

void assertOutOfCoverageResponse(const Navigation::OfflineMapViewportResponse &response,
                                 const char *label)
{
    expect(response.package_status == Navigation::OfflineMapPackageStatus::READY,
           std::string(label) + ": package status must remain READY");
    expect(response.viewport_status == Navigation::OfflineMapViewportStatus::OUT_OF_COVERAGE,
           std::string(label) + ": viewport status must be OUT_OF_COVERAGE");
    expect(response.orientation_mode == Navigation::OfflineMapOrientationMode::NORTH_UP,
           std::string(label) + ": out-of-coverage must stay NORTH_UP");
    expect(response.road_overlay_state == Navigation::OfflineMapRoadOverlayState::EMPTY,
           std::string(label) + ": overlay state must be EMPTY");
    expect(response.road_overlay_format == Navigation::OfflineMapRoadOverlayFormat::NONE,
           std::string(label) + ": overlay format must be NONE");
    expect(response.road_overlay_payload.empty(),
           std::string(label) + ": overlay payload must be empty");
}

void assertCorruptUnavailableResponse(const Navigation::OfflineMapViewportResponse &response,
                                      const char *label)
{
    expect(response.package_status == Navigation::OfflineMapPackageStatus::PACKAGE_CORRUPT,
           std::string(label) + ": package status must be PACKAGE_CORRUPT");
    expect(response.viewport_status == Navigation::OfflineMapViewportStatus::VIEW_UNAVAILABLE,
           std::string(label) + ": viewport status must be VIEW_UNAVAILABLE");
    expect(response.orientation_mode == Navigation::OfflineMapOrientationMode::NORTH_UP,
           std::string(label) + ": corrupt response must fail closed to NORTH_UP");
    expect(response.road_overlay_state == Navigation::OfflineMapRoadOverlayState::EMPTY,
           std::string(label) + ": overlay state must be EMPTY");
    expect(response.road_overlay_format == Navigation::OfflineMapRoadOverlayFormat::NONE,
           std::string(label) + ": overlay format must be NONE");
    expect(response.road_overlay_payload.empty(),
           std::string(label) + ": overlay payload must be empty");
}
}  // namespace

extern "C" int storage_dev_get_base_path(const enum StorageDevID dev_id,
                                           const char **base_path)
{
    if (dev_id != STORAGE_DEV_0 || base_path == nullptr || g_storage_base_path.empty())
    {
        return -1;
    }

    *base_path = g_storage_base_path.c_str();
    return 0;
}

extern "C" void platformLogError(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}

extern "C" void platformLogWarn(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}

extern "C" void platformLogInfo(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}

extern "C" void platformLogDebug(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}

int main()
{
    try
    {
        {
            const FixturePackage valid_fixture(TileStoreMode::VALID);
            g_storage_base_path = valid_fixture.root_dir.string();

            Navigation::OfflineMapService service;
            expect(service.isRunning(), "valid fixture: service must start");
            expect(service.getPackageStatus() == Navigation::OfflineMapPackageStatus::READY,
                   "valid fixture: package must discover as READY");

            Navigation::OfflineMapViewportRequest north_up_request = makeInCoverageRequest();
            const auto north_up_response = service.evaluateViewport(north_up_request);
            assertNorthUpBaseline(north_up_response, valid_fixture.tile_payload);

            Navigation::OfflineMapViewportRequest heading_up_request = makeInCoverageRequest();
            heading_up_request.heading_valid = true;
            heading_up_request.heading_deg = kHeadingUpDeg;
            const auto heading_up_response = service.evaluateViewport(heading_up_request);

            assertReadyRoadOverlay(heading_up_response,
                                   Navigation::OfflineMapOrientationMode::HEADING_UP,
                                   "heading-up response");
            expect(heading_up_response.road_overlay_payload != north_up_response.road_overlay_payload,
                   "heading-up response: payload must differ from NORTH_UP baseline");

            Navigation::OfflineMapViewportRequest out_of_coverage_request = makeInCoverageRequest();
            out_of_coverage_request.center_lon_wgs84 = kOutOfCoverageLon;
            const auto out_of_coverage_response = service.evaluateViewport(out_of_coverage_request);

            assertOutOfCoverageResponse(out_of_coverage_response, "out-of-coverage response");
            expect(service.getPackageStatus() == Navigation::OfflineMapPackageStatus::READY,
                   "out-of-coverage response: package status must remain READY");
        }

        {
            const FixturePackage corrupt_fixture(TileStoreMode::RUNTIME_CORRUPT);
            g_storage_base_path = corrupt_fixture.root_dir.string();

            Navigation::OfflineMapService service;
            expect(service.isRunning(), "corrupt fixture: service must still start");
            expect(service.getPackageStatus() == Navigation::OfflineMapPackageStatus::READY,
                   "corrupt fixture: startup package status must remain READY before request-time failure");

            const Navigation::OfflineMapViewportRequest corrupt_request = makeInCoverageRequest();
            const auto first_corrupt_response = service.evaluateViewport(corrupt_request);
            assertCorruptUnavailableResponse(first_corrupt_response, "first corrupt response");
            expect(service.getPackageStatus() == Navigation::OfflineMapPackageStatus::PACKAGE_CORRUPT,
                   "first corrupt response: service status must latch PACKAGE_CORRUPT");

            const auto repeated_corrupt_response = service.evaluateViewport(corrupt_request);
            assertCorruptUnavailableResponse(repeated_corrupt_response, "repeated corrupt response");
            expect(service.getPackageStatus() == Navigation::OfflineMapPackageStatus::PACKAGE_CORRUPT,
                   "repeated corrupt response: package status must stay latched as PACKAGE_CORRUPT");
        }

        std::cout
            << "MAP-SW-1B harness passed: HEADING_UP differs from NORTH_UP, out-of-coverage stays READY, and corrupt TILES.BIN latches PACKAGE_CORRUPT.\n";
        return 0;
    }
    catch (const std::exception &ex)
    {
        std::cerr << "MAP-SW-1B harness failed: " << ex.what() << '\n';
        return 1;
    }
}
