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
constexpr size_t kTileDirectoryEntries = 12u * 12u;
constexpr size_t kTilePayloadBytes = (256u * 256u) / 8u;
constexpr uint16_t kTargetTileId = 65;
constexpr size_t kImplicitTilePayloadBaseOffset = kTileStoreHeaderBytes + (kTileDirectoryEntries * kTileDirectoryEntryBytes);
constexpr size_t kTargetTilePayloadOffset = kImplicitTilePayloadBaseOffset
    + (static_cast<size_t>(kTargetTileId) * kTilePayloadBytes);
constexpr double kFixtureLat = 30.2940;
constexpr double kFixtureLon = 119.9860;
constexpr uint16_t kViewportPx = 256;

struct PixelPoint
{
    int x;
    int y;
};

std::string g_storage_base_path;

constexpr std::array<PixelPoint, 4> kLitPoints = {{
    {11, 7},
    {173, 51},
    {33, 201},
    {220, 129},
}};

constexpr std::array<PixelPoint, 4> kDarkPoints = {{
    {0, 0},
    {172, 51},
    {33, 200},
    {221, 129},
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

struct FixturePackage
{
    fs::path root_dir;
    fs::path package_dir;
    std::vector<uint8_t> tile_payload;

    FixturePackage()
        : root_dir()
        , package_dir()
        , tile_payload(makeAsymmetricTilePayload())
    {
        char path_template[] = "/tmp/mapsw1a-fixture-XXXXXX";
        char *created_dir = ::mkdtemp(path_template);
        expect(created_dir != nullptr, "mkdtemp failed");

        root_dir = fs::path(created_dir);
        package_dir = root_dir / "YHMAP";
        fs::create_directories(package_dir);

        std::vector<uint8_t> tile_store(kTargetTilePayloadOffset + kTilePayloadBytes, 0u);
        const size_t directory_entry_offset = kTileStoreHeaderBytes
            + (static_cast<size_t>(kTargetTileId) * kTileDirectoryEntryBytes);
        writeLe32(&tile_store, directory_entry_offset + 0u, static_cast<uint32_t>(kTargetTilePayloadOffset));
        writeLe32(&tile_store, directory_entry_offset + 4u, static_cast<uint32_t>(kTilePayloadBytes));
        std::copy(tile_payload.begin(), tile_payload.end(), tile_store.begin() + static_cast<std::ptrdiff_t>(kTargetTilePayloadOffset));

        std::vector<uint8_t> landmark_store(kImplicitTilePayloadBaseOffset, 0u);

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

void assertReadyNorthUpResponse(const Navigation::OfflineMapViewportResponse &response,
                                const std::vector<uint8_t> &expected_payload,
                                const char *label)
{
    expect(response.package_status == Navigation::OfflineMapPackageStatus::READY,
           std::string(label) + ": package status must stay READY");
    expect(response.viewport_status == Navigation::OfflineMapViewportStatus::VIEW_READY,
           std::string(label) + ": viewport must be VIEW_READY");
    expect(response.orientation_mode == Navigation::OfflineMapOrientationMode::NORTH_UP,
           std::string(label) + ": heading_valid=false must force NORTH_UP");
    expect(response.road_overlay_state == Navigation::OfflineMapRoadOverlayState::READY,
           std::string(label) + ": road overlay must be READY");
    expect(response.road_overlay_format == Navigation::OfflineMapRoadOverlayFormat::BITMAP_1BPP_VIEW,
           std::string(label) + ": overlay format must remain 1BPP view bitmap");
    expect(response.road_overlay_width_px == kViewportPx,
           std::string(label) + ": overlay width must match request");
    expect(response.road_overlay_height_px == kViewportPx,
           std::string(label) + ": overlay height must match request");
    expect(!response.road_overlay_payload.empty(),
           std::string(label) + ": package-backed payload must be non-empty");
    expect(response.road_overlay_payload == expected_payload,
           std::string(label) + ": payload must match fixture tile exactly");

    for (const PixelPoint point : kLitPoints)
    {
        expect(readBitmapPixel(response.road_overlay_payload, kViewportPx, point),
               std::string(label) + ": expected lit asymmetric sample missing");
    }

    for (const PixelPoint point : kDarkPoints)
    {
        expect(!readBitmapPixel(response.road_overlay_payload, kViewportPx, point),
               std::string(label) + ": expected dark asymmetric sample unexpectedly lit");
    }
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
        const FixturePackage fixture;
        g_storage_base_path = fixture.root_dir.string();

        Navigation::OfflineMapService service;
        expect(service.isRunning(), "service must start against the generated fixture package");
        expect(service.getPackageStatus() == Navigation::OfflineMapPackageStatus::READY,
               "fixture package must discover as READY");

        Navigation::OfflineMapViewportRequest request;
        request.center_lat_wgs84 = kFixtureLat;
        request.center_lon_wgs84 = kFixtureLon;
        request.viewport_width_px = kViewportPx;
        request.viewport_height_px = kViewportPx;
        request.heading_valid = false;
        request.heading_deg = 0.0f;

        const auto zero_heading_response = service.evaluateViewport(request);

        request.heading_deg = 137.5f;
        const auto changed_heading_response = service.evaluateViewport(request);

        assertReadyNorthUpResponse(zero_heading_response, fixture.tile_payload, "zero-heading call");
        assertReadyNorthUpResponse(changed_heading_response, fixture.tile_payload, "changed-heading call");
        expect(zero_heading_response.road_overlay_payload == changed_heading_response.road_overlay_payload,
               "heading_deg must not change NORTH_UP payload when heading_valid=false");

        std::cout << "MAP-SW-1A harness passed: tile_id=65 fixture returned READY/VIEW_READY/NORTH_UP with stable payload.\n";
        return 0;
    }
    catch (const std::exception &ex)
    {
        std::cerr << "MAP-SW-1A harness failed: " << ex.what() << '\n';
        return 1;
    }
}
