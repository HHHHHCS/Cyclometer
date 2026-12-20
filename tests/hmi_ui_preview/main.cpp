// Host preview driver: boots the real Hmi::Ui::LvglUi, feeds it real wall-clock
// 20 ms update ticks and real InputEvents, and captures its framebuffer as PPM.
// render_previews.py converts the PPMs to PNG with Pillow.

#include "preview_platform.hpp"
#include "ui_types.hpp"
#include "lvgl/lvgl_ui.hpp"

#include "lvgl.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
using namespace Hmi::Ui;
namespace fs = std::filesystem;

constexpr int kWidth = 320;
constexpr int kHeight = 240;
constexpr double kPi = 3.14159265358979323846;

InputEvent shortPress(Key key)
{
    InputEvent e;
    e.key = key;
    e.type = KeyEventType::ShortPress;
    e.duration_ms = 80;
    return e;
}

InputEvent longPress(Key key)
{
    InputEvent e;
    e.key = key;
    e.type = KeyEventType::LongPress;
    e.duration_ms = 900;
    return e;
}

// 40 smooth points (39 steps of 8.2 m, ~320 m total) around Hangzhou West Lake.
// Heading starts and ends at 87 deg with zero turn-rate at both ends, producing
// a gentle S-curve whose final tangent matches Model::heading_deg.
std::vector<TrackPoint> makeRideTrack()
{
    constexpr int kCount = 40;
    constexpr double kStepMetres = 8.2;
    constexpr double kBaseLat = 30.2530;
    constexpr double kBaseLon = 120.1490;
    constexpr double kBaseHeadingDeg = 87.0;

    std::vector<TrackPoint> pts;
    pts.reserve(kCount);
    double lat = kBaseLat;
    double lon = kBaseLon;
    const double latRad = kBaseLat * kPi / 180.0;
    for (int i = 0; i < kCount; ++i)
    {
        pts.push_back(TrackPoint{lat, lon});
        if (i == kCount - 1)
            break;
        const double tMid = (static_cast<double>(i) + 0.5) / static_cast<double>(kCount - 1);
        const double window = std::sin(kPi * tMid);
        const double bend = 116.0 * std::sin(2.0 * kPi * tMid) * window * window;
        const double hdg = (kBaseHeadingDeg + bend) * kPi / 180.0;
        lat += kStepMetres * std::cos(hdg) / 110540.0;
        lon += kStepMetres * std::sin(hdg) / (111320.0 * std::cos(latRad));
    }
    return pts;
}

Model makeRideModel()
{
    Model m;
    m.speed_kph = 24.8f;
    m.heading_deg = 87.0f;
    m.altitude_m = 36.0f;
    m.temperature_c = 21.4f;
    m.gnss_valid = true;
    m.position_valid = true;
    m.heading_valid = true;
    m.clock_valid = true;
    m.altitude_valid = true;
    m.fix = FixState::Fix3D;
    m.hour = 9;
    m.minute = 41;
    m.timer_paused = false;
    m.ride_valid = true;
    m.moving = true;
    m.trip_km = 8.42;
    m.odometer_km = 128.6;
    m.elapsed_seconds = 1425; // 23:45
    m.settings.brightness_percent = 100;
    m.settings.auto_dim = false;
    m.settings.orientation = OrientationMode::HeadingUp;
    m.track = makeRideTrack();
    return m;
}

Model makeNoFixModel()
{
    Model m;
    m.gnss_valid = false;
    m.position_valid = false;
    m.heading_valid = false;
    m.clock_valid = false;
    m.altitude_valid = false;
    m.fix = FixState::NoFix;
    m.hour = 0;
    m.minute = 0;
    m.timer_paused = false;
    m.ride_valid = false;
    m.moving = false;
    m.speed_kph = 0.0f;
    m.heading_deg = 0.0f;
    m.altitude_m = 0.0f;
    m.temperature_c = 21.4f;
    m.trip_km = 0.0;
    m.odometer_km = 0.0;
    m.elapsed_seconds = 0;
    m.settings.brightness_percent = 100;
    m.settings.auto_dim = false;
    m.settings.orientation = OrientationMode::HeadingUp;
    return m;
}

int gFailures = 0;

void check(bool condition, const char *what)
{
    if (!condition)
    {
        ++gFailures;
        std::printf("[FAIL] %s\n", what);
    }
}

void expectCommand(const std::optional<Command> &cmd, CommandType expected, const char *what)
{
    check(cmd.has_value() && cmd->type == expected, what);
}

void expectNoCommand(const std::optional<Command> &cmd, const char *what)
{
    check(!cmd.has_value(), what);
}

void dumpLvglMemory(const char *stage)
{
    lv_mem_monitor_t mon;
    std::memset(&mon, 0, sizeof(mon));
    lv_mem_monitor(&mon);
    std::printf("[lvgl-mem] %s: total=%u used=%u free=%u max_used=%u biggest_free=%u usage=%u%% frag=%u%%\n", stage,
                static_cast<unsigned>(mon.total_size), static_cast<unsigned>(mon.total_size - mon.free_size),
                static_cast<unsigned>(mon.free_size), static_cast<unsigned>(mon.max_used),
                static_cast<unsigned>(mon.free_biggest_size), static_cast<unsigned>(mon.used_pct),
                static_cast<unsigned>(mon.frag_pct));
}

bool capture(PreviewPlatform &platform, const fs::path &outDir, const char *name)
{
    const fs::path path = outDir / name;
    if (!platform.writePpm(path.string()))
    {
        ++gFailures;
        std::printf("[FAIL] could not write %s\n", path.string().c_str());
        return false;
    }
    std::printf("[capture] %-18s present=%u overlayReq=%u overlayReady=%u\n", name, platform.presentCalls(),
                platform.overlayRequests(), platform.overlayReady());
    return true;
}

void checkBalancedBuffers(const PreviewPlatform &pf, const char *stage)
{
    const bool ok = pf.bytesStillAllocated() == 0 && pf.allocations() == pf.frees() && pf.frees() > 0;
    std::printf("[buffers] %s: alloc=%u free=%u bytes_allocated=%llu peak=%llu leftover=%llu\n", stage,
                pf.allocations(), pf.frees(), static_cast<unsigned long long>(pf.allocatedBytes()),
                static_cast<unsigned long long>(pf.peakAllocatedBytes()),
                static_cast<unsigned long long>(pf.bytesStillAllocated()));
    check(ok, "allocateBuffer/freeBuffer must be balanced after shutdown");
}

} // namespace

int main(int argc, char **argv)
{
    std::string outDir = "out";
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--out-dir") == 0 && i + 1 < argc)
        {
            outDir = argv[++i];
        }
        else
        {
            std::printf("usage: %s [--out-dir DIR]\n", argv[0]);
            return 2;
        }
    }
    std::error_code ec;
    fs::create_directories(outDir, ec);
    if (ec)
    {
        std::printf("[FAIL] cannot create output directory %s: %s\n", outDir.c_str(), ec.message().c_str());
        return 2;
    }

    // =========================================================================
    // Scenario A: valid ride, full page cycle, every key command and re-init
    // =========================================================================
    {
        PreviewPlatform pf;
        Model m = makeRideModel();
        {
            const Settings defaults;
            check(defaults.brightness_percent == 100 && !defaults.auto_dim &&
                      defaults.orientation == OrientationMode::HeadingUp,
                  "Ui::Settings defaults must be 100% / auto-dim off / HeadingUp (sunlight policy)");
            check(m.settings.brightness_percent == 100 && !m.settings.auto_dim,
                  "ride sample model uses the default 100% / auto-dim off settings");
        }
        LvglUi ui;
        check(ui.initialize(pf, kWidth, kHeight), "LvglUi::initialize(320,240)");
        auto step = [&]()
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            ui.update(m);
        };
        auto settle = [&]()
        {
            step();
            step();
        };

        // Real-time splash: capture mid-progress, then let the 1.25 s splash end.
        for (int i = 0; i < 30; ++i)
            step();
        capture(pf, outDir, "splash.ppm");
        for (int i = 0; i < 42; ++i)
            step();
        settle();
        dumpLvglMemory("ride rendered");
        capture(pf, outDir, "ride.ppm");
        check(pf.presentCalls() > 0, "real platform.present must be called for ride");

        // Raw Press events must be ignored; K0 advances to ROUTE.
        {
            InputEvent raw = shortPress(Key::Key0);
            raw.type = KeyEventType::Press;
            check(!ui.handleInput(raw).has_value(), "raw Press must be ignored");
        }
        pf.setOverlayEnabled(true);
        expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "K0 short on RIDE returns no command");
        settle();
        capture(pf, outDir, "route.ppm");
        check(pf.overlayReady() > 0, "route map must request a ready 1bpp overlay");

        // ROUTE: K1 toggles orientation; K3 short/long are timer commands.
        {
            auto c = ui.handleInput(shortPress(Key::Key1));
            expectCommand(c, CommandType::ToggleOrientation, "ROUTE K1 short -> ToggleOrientation");
            m.settings.orientation = OrientationMode::NorthUp;
            settle();
            check(pf.overlayReady() >= 2, "orientation change must trigger a fresh overlay fetch");
            c = ui.handleInput(shortPress(Key::Key1));
            expectCommand(c, CommandType::ToggleOrientation, "ROUTE K1 short (HeadingUp) -> ToggleOrientation");
            m.settings.orientation = OrientationMode::HeadingUp;
            settle();
            expectCommand(ui.handleInput(shortPress(Key::Key3)), CommandType::ToggleTimer,
                          "ROUTE K3 short -> ToggleTimer");
            expectCommand(ui.handleInput(longPress(Key::Key3)), CommandType::ResetTimer,
                          "ROUTE K3 long -> ResetTimer");
        }

        // K0 advances to CONTROL (no overlay needed there).
        pf.setOverlayEnabled(false);
        expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "K0 short on ROUTE returns no command");
        settle();
        capture(pf, outDir, "control.ppm");

        // CONTROL: verify the three rows' commands and selection wrapping.
        {
            expectCommand(ui.handleInput(shortPress(Key::Key3)), CommandType::CycleBrightness,
                          "CONTROL row0 K3 short -> CycleBrightness");
            const int b = static_cast<int>(m.settings.brightness_percent);
            m.settings.brightness_percent = static_cast<uint8_t>(b >= 100 ? 40 : (b < 40 ? 40 : std::min(100, b + 20)));
            check(m.settings.brightness_percent == 40, "brightness command wraps 100 -> 40");
            settle();

            expectNoCommand(ui.handleInput(shortPress(Key::Key1)), "CONTROL K1 short selects next row");
            expectCommand(ui.handleInput(shortPress(Key::Key3)), CommandType::ToggleAutoDim,
                          "CONTROL row1 K3 short -> ToggleAutoDim");
            m.settings.auto_dim = !m.settings.auto_dim;
            settle();

            expectNoCommand(ui.handleInput(shortPress(Key::Key1)), "CONTROL K1 short selects row2");
            expectCommand(ui.handleInput(shortPress(Key::Key3)), CommandType::ToggleOrientation,
                          "CONTROL row2 K3 short -> ToggleOrientation");
            m.settings.orientation = OrientationMode::NorthUp;
            settle();
            capture(pf, outDir, "control_edited.ppm");

            expectCommand(ui.handleInput(longPress(Key::Key3)), CommandType::ToggleOrientation,
                          "CONTROL row2 K3 long behaves like short");
            expectNoCommand(ui.handleInput(shortPress(Key::Key1)), "CONTROL K1 wraps row2 -> row0");
            settle();
        }

        // K0 wraps CONTROL -> RIDE.  North-up, brightness 40 and auto-dim on are visible.
        expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "K0 short on CONTROL wraps to RIDE");
        settle();
        capture(pf, outDir, "ride_northup.ppm");

        // RIDE: K1 -> ToggleOrientation; K3 short -> ToggleTimer; K3 long -> ResetTimer.
        {
            auto c = ui.handleInput(shortPress(Key::Key1));
            expectCommand(c, CommandType::ToggleOrientation, "RIDE K1 short -> ToggleOrientation");
            m.settings.orientation = OrientationMode::HeadingUp;
            settle();

            c = ui.handleInput(longPress(Key::Key1));
            check(!c.has_value(), "RIDE K1 long is ignored");
            c = ui.handleInput(longPress(Key::Key0));
            check(!c.has_value(), "K0 long is ignored");

            c = ui.handleInput(shortPress(Key::Key3));
            expectCommand(c, CommandType::ToggleTimer, "RIDE K3 short -> ToggleTimer");
            m.timer_paused = true;
            settle();
            capture(pf, outDir, "ride_paused.ppm");

            c = ui.handleInput(longPress(Key::Key3));
            expectCommand(c, CommandType::ResetTimer, "RIDE K3 long -> ResetTimer");
            m.elapsed_seconds = 0;
            m.timer_paused = false;
            settle();

            // Other keys and raw press events must never mutate RIDE or emit commands.
            c = ui.handleInput(shortPress(Key::Key2));
            check(!c.has_value(), "K2 is ignored");
            c = ui.handleInput(longPress(Key::Key5));
            check(!c.has_value(), "K5 long is ignored");
        }

        dumpLvglMemory("all pages built");
        ui.shutdown();
        ui.shutdown(); // idempotent
        ui.update(m);  // safe after shutdown
        check(!ui.handleInput(shortPress(Key::Key0)).has_value(), "handleInput after shutdown returns nullopt");
        checkBalancedBuffers(pf, "after first shutdown");

        // Re-initialize the same LvglUi instance (checks clean LVGL/display rebuild).
        // Skip splash with a short K0, then verify the real renderer still works.
        check(ui.initialize(pf, kWidth, kHeight), "LvglUi re-initialize after shutdown");
        m = makeRideModel();
        ui.update(m);
        expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "K0 short skips splash");
        settle();
        capture(pf, outDir, "reinit_ride.ppm");
        ui.shutdown();
        checkBalancedBuffers(pf, "after re-init shutdown");
    }

    // =========================================================================
    // Scenario B: no fix at all -> elegant empty states on RIDE and ROUTE
    // =========================================================================
    {
        PreviewPlatform pf;
        Model m = makeNoFixModel();
        LvglUi ui;
        check(ui.initialize(pf, kWidth, kHeight), "initialize no-fix view");
        auto step = [&]()
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            ui.update(m);
        };
        for (int i = 0; i < 70; ++i)
            step();
        step();
        step();
        capture(pf, outDir, "ride_nofix.ppm");
        expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "K0 to ROUTE while no fix");
        step();
        step();
        capture(pf, outDir, "route_nofix.ppm");
        ui.shutdown();
        checkBalancedBuffers(pf, "no-fix view shutdown");
    }

    // =========================================================================
    // Scenario C: valid ROUTE without an offline overlay -> procedural world grid
    // =========================================================================
    {
        PreviewPlatform pf;
        Model m = makeRideModel();
        LvglUi ui;
        check(ui.initialize(pf, kWidth, kHeight), "initialize plain-route view");
        auto step = [&]()
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            ui.update(m);
        };
        for (int i = 0; i < 70; ++i)
            step();
        step();
        expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "K0 to ROUTE without overlay");
        step();
        step();
        capture(pf, outDir, "route_plain.ppm");
        ui.shutdown();
        checkBalancedBuffers(pf, "plain-route view shutdown");
    }

    // =========================================================================
    // Scenario D: orientation consistency when the overlay service falls back
    // to NORTH_UP although the UI requested heading-up.  The returned overlay
    // flag is authoritative, so track, marker and road bitmap must all be
    // north-up: the frame must equal a normal explicit NORTH_UP frame.
    // =========================================================================
    {
        std::vector<uint16_t> referenceNorthUp;

        // Reference: explicit NORTH_UP setting, so request.heading_up=false and
        // a normal service returns overlay.heading_up=false.
        {
            PreviewPlatform pf;
            Model m = makeRideModel();
            m.settings.orientation = OrientationMode::NorthUp;
            pf.setOverlayEnabled(true);
            LvglUi ui;
            check(ui.initialize(pf, kWidth, kHeight), "initialize explicit NORTH_UP overlay reference");
            auto step = [&]()
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                ui.update(m);
            };
            for (int i = 0; i < 70; ++i)
                step();
            step();
            step();
            expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "reference K0 to ROUTE");
            step();
            step();
            check(pf.overlayReady() > 0, "explicit NORTH_UP reference must use a usable overlay");
            referenceNorthUp = pf.framebuffer();
            ui.shutdown();
            checkBalancedBuffers(pf, "explicit NORTH_UP overlay reference shutdown");
        }

        // Mismatch: model requests heading-up (HeadingUp + valid heading), but
        // the synthetic service falls back to NORTH_UP in the returned overlay.
        {
            PreviewPlatform pf;
            Model m = makeRideModel(); // default HeadingUp, heading 87 deg, valid fix
            pf.setOverlayEnabled(true);
            pf.setOverlayHeadingUpFallback(true);
            LvglUi ui;
            check(ui.initialize(pf, kWidth, kHeight), "initialize overlay NORTH_UP fallback view");
            auto step = [&]()
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                ui.update(m);
            };
            for (int i = 0; i < 70; ++i)
                step();
            step();
            step();
            expectNoCommand(ui.handleInput(shortPress(Key::Key0)), "fallback K0 to ROUTE");
            step();
            step();
            check(pf.overlayReady() > 0, "fallback view must receive a usable overlay");

            size_t differingPixels = 0;
            const std::vector<uint16_t> &fb = pf.framebuffer();
            if (fb.size() == referenceNorthUp.size())
            {
                for (size_t i = 0; i < fb.size(); ++i)
                {
                    if (fb[i] != referenceNorthUp[i])
                        ++differingPixels;
                }
            }
            else
            {
                differingPixels = static_cast<size_t>(-1);
            }
            std::printf("[orientation] request heading_up=true + overlay.heading_up=false vs explicit NORTH_UP reference: differing pixels=%zu\n",
                        differingPixels);
            check(differingPixels == 0,
                  "service NORTH_UP fallback must match explicit NORTH_UP frame (north-up track + overlay roads, not rotated track only)");

            // Keep a diagnostic PPM for manual inspection; it lives in a
            // subdirectory, so it is not counted among the 11 final PNG frames.
            const fs::path diagDir = fs::path(outDir) / "diagnostics";
            fs::create_directories(diagDir, ec);
            capture(pf, diagDir, "route_overlay_fallback.ppm");

            // Heading-only changes while the effective orientation is NORTH_UP
            // (fallback) must not schedule/perform a map redraw.
            const uint32_t requestsBeforeHeading = pf.overlayRequests();
            m.heading_deg = 124.0f;
            step();
            step();
            check(pf.overlayRequests() == requestsBeforeHeading,
                  "NORTH_UP fallback must not redraw the map for a heading-only change");
            std::this_thread::sleep_for(std::chrono::milliseconds(270));
            ui.update(m);
            check(pf.overlayRequests() == requestsBeforeHeading,
                  "NORTH_UP fallback stays north-up after the heading redraw interval (no overlay refetch)");

            // Conversely, when a usable heading-up overlay is in effect, a
            // heading-only change must eventually refresh the map within the
            // 250 ms throttle window.
            pf.setOverlayHeadingUpFallback(false);
            m.settings.orientation = OrientationMode::NorthUp;
            step();
            step();
            m.settings.orientation = OrientationMode::HeadingUp;
            step();
            step();
            const uint32_t requestsHeadingUp = pf.overlayRequests();
            m.heading_deg = 140.0f;
            bool refreshed = false;
            for (int i = 0; i < 20 && !refreshed; ++i)
            {
                step();
                if (pf.overlayRequests() > requestsHeadingUp)
                    refreshed = true;
            }
            check(refreshed, "heading-up overlay mode must refresh the map for a heading change (throttled)");
            check(pf.overlayRequests() == requestsHeadingUp + 1,
                  "heading-up refresh should issue one overlay request");

            ui.shutdown();
            checkBalancedBuffers(pf, "overlay NORTH_UP fallback view shutdown");
        }
    }

    if (gFailures != 0)
    {
        std::printf("[FAIL] preview finished with %d failure(s)\n", gFailures);
        return 1;
    }
    std::printf("[OK] all preview scenarios and input-command checks passed\n");
    return 0;
}
