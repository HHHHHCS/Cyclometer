// Drive the real portrait LvglUi with the three hardware buttons.  The PPM
// files are inspected and converted to PNG by render_previews.py.
#include "preview_platform.hpp"
#include "lvgl/lvgl_ui.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

namespace
{
using namespace Hmi::Ui;
namespace fs = std::filesystem;
constexpr int kWidth = PreviewPlatform::kWidth;
constexpr int kHeight = PreviewPlatform::kHeight;
int failures = 0;
fs::path outputBase = "out";

void check(bool ok, const char *what)
{
    if (!ok)
    {
        ++failures;
        std::printf("[FAIL] %s\n", what);
    }
}
void expect(CommandType type, const std::optional<Command> &cmd, const char *what)
{
    if (type == CommandType::None)
        check(!cmd.has_value(), what);
    else
        check(cmd.has_value() && cmd->type == type, what);
}
InputEvent tap(Key key, bool longer = false)
{
    if (longer)
        return InputEvent{key, KeyEventType::LongPress, 900u};
    return InputEvent{key, KeyEventType::ShortPress, 80u};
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
    m.ride_valid = true;
    m.moving = true;
    m.trip_km = 8.42;
    m.odometer_km = 128.6;
    m.elapsed_seconds = 1425;
    m.settings.orientation = OrientationMode::HeadingUp;
    for (int i = 0; i < 40; ++i)
    {
        const double u = i / 39.0;
        const double bend = 0.007 * std::sin(u * 4.5) * std::sin(3.14159265358979323846 * u);
        m.track.push_back(TrackPoint{30.253 + 0.0028 * u, 120.149 + bend});
    }
    return m;
}
void checkBalanced(const PreviewPlatform &pf, const char *stage)
{
    std::printf("[buffers] %s: alloc=%u free=%u live_bytes=%llu peak=%llu\n", stage, pf.allocations(),
                pf.frees(), static_cast<unsigned long long>(pf.bytesStillAllocated()),
                static_cast<unsigned long long>(pf.peakAllocatedBytes()));
    check(pf.bytesStillAllocated() == 0 && pf.allocations() == pf.frees() && pf.frees() > 0,
          "every platform buffer freed on shutdown");
}
struct Canvas
{
    PreviewPlatform pf;
    LvglUi ui;
    fs::path outDir;
    void init(bool overlay = false)
    {
        pf.setOverlayEnabled(overlay);
        check(ui.initialize(pf, kWidth, kHeight), "portrait initialize");
    }
    void end()
    {
        ui.shutdown();
        ui.shutdown();
        checkBalanced(pf, "shutdown");
    }
    void update(const Model &m)
    {
        ui.update(m);
        check(pf.framebuffer().size() == size_t(kWidth) * kHeight, "portrait framebuffer size");
    }
    void shot(const Model &m, const char *name)
    {
        update(m);
        fs::create_directories(outDir);
        const fs::path p = outDir / (std::string(name) + ".ppm");
        check(pf.writePpm(p.string()), name);
        std::printf("[capture] %s\n", name);
    }
};
void run()
{
    Canvas c;
    c.outDir = outputBase;
    c.init();
    Model m = makeRideModel();
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4)), "confirm does not skip splash");
    for (int i = 0; i < 30; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        c.update(m);
    }
    c.shot(m, "splash");
    check(c.pf.presentCalls() > 0, "splash presents frames");
    std::this_thread::sleep_for(std::chrono::milliseconds(850));
    c.shot(m, "ride");
    c.pf.setOverlayEnabled(true);
    // Other legacy switch inputs are deliberately inert.
    for (Key key : {Key::Key1, Key::None})
    {
        expect(CommandType::None, c.ui.handleInput(tap(key)), "unused key is ignored");
        expect(CommandType::None, c.ui.handleInput(tap(key, true)), "unused long key ignored");
    }
    for (KeyEventType type : {KeyEventType::Press, KeyEventType::None})
        expect(CommandType::None, c.ui.handleInput(InputEvent{Key::Key0, type, 30}), "raw event ignored");
    for (Key key : {Key::Key3, Key::Key2, Key::Key5, Key::Key0})
        expect(CommandType::None, c.ui.handleInput(tap(key, true)), "long direction key ignored on ride");
    expect(CommandType::ToggleTimer, c.ui.handleInput(tap(Key::Key4)), "center pauses timer");
    m.timer_paused = true;
    c.shot(m, "ride_paused");
    expect(CommandType::ToggleTimer, c.ui.handleInput(tap(Key::Key4)), "center resumes timer");
    m.timer_paused = false;
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4, true)), "long confirm asks before reset");
    c.shot(m, "reset_confirm");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down cancels reset confirmation");
    c.pf.clearFramebuffer();
    c.shot(m, "ride_again");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4, true)), "arm reset again");
    expect(CommandType::ResetTimer, c.ui.handleInput(tap(Key::Key4)), "confirm resets timer");
    m.elapsed_seconds = 0;
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right enters route");
    c.shot(m, "route");
    check(c.pf.overlayReady() > 0, "route fetches a portrait overlay");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up has no route-page action");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down has no route-page action");
    expect(CommandType::ToggleOrientation, c.ui.handleInput(tap(Key::Key4)), "confirm toggles route orientation");
    m.settings.orientation = OrientationMode::NorthUp;
    c.update(m);
    expect(CommandType::ToggleOrientation, c.ui.handleInput(tap(Key::Key4)), "confirm returns route orientation");
    m.settings.orientation = OrientationMode::HeadingUp;
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4, true)), "long confirm has no route action");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key5)), "left returns route to ride");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right enters route from ride");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right enters control from route");
    c.pf.setOverlayEnabled(false);
    c.shot(m, "control");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up wraps brightness to orientation");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down wraps orientation to brightness");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4)), "center enters brightness editor");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down lowers brightness in editor");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up raises brightness in editor");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key5)), "left lowers brightness in editor");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right raises brightness in editor");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down lowers final brightness in editor");
    c.shot(m, "edit_brightness");
    {
        const auto cmd = c.ui.handleInput(tap(Key::Key4));
        expect(CommandType::SetBrightness, cmd, "confirm commits brightness once");
        check(cmd.has_value() && cmd->brightness_percent == 80, "saved brightness is the edited value");
    }
    m.settings.brightness_percent = 80;
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down selects auto-dim");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4)), "center edits auto-dim");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up toggles boolean while editing");
    c.shot(m, "edit_autodim");
    expect(CommandType::ToggleAutoDim, c.ui.handleInput(tap(Key::Key4)), "save auto dim");
    m.settings.auto_dim = true;
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key2)), "down selects map orientation");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4)), "center edits map orientation");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right toggles map orientation preview");
    c.shot(m, "edit_orientation");
    expect(CommandType::ToggleOrientation, c.ui.handleInput(tap(Key::Key4)), "save orientation once");
    m.settings.orientation = OrientationMode::NorthUp;
    c.update(m);
    // Page left/right works from Control too, so it cannot trap the user.
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right leaves control for ride");
    expect(CommandType::ToggleTimer, c.ui.handleInput(tap(Key::Key4)), "right wrap lands on ride");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key5)), "left returns ride to control");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key5)), "left moves control to route");
    expect(CommandType::ToggleOrientation, c.ui.handleInput(tap(Key::Key4)), "left wrap lands on route");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up ignored on route");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right returns route to control");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3, true)), "long direction has no shortcut");
    c.ui.shutdown();
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "input ignored after shutdown");
    checkBalanced(c.pf, "after edit sequence");
    c.init(true);
    c.shot(m, "reinit_ride");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4)), "confirm does not skip splash");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "short up skips splash");
    c.shot(m, "reinit_ride_ready");
    c.ui.handleInput(tap(Key::Key0));
    c.ui.handleInput(tap(Key::Key0));
    c.pf.setOverlayEnabled(false);
    c.shot(m, "reinit_control");
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key4)), "confirm reopens brightness editor");
    c.update(m);
    check(c.ui.initialize(c.pf, 320, 240) == false, "landscape dimensions rejected");
    c.end();
}
void runNoFix()
{
    Canvas c;
    c.outDir = outputBase;
    c.init();
    Model m;
    c.update(m);
    expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up ends splash without navigation");
    c.shot(m, "ride_nofix");
    c.ui.handleInput(tap(Key::Key0));
    c.pf.setOverlayEnabled(true);
    c.shot(m, "route_nofix");
    check(c.pf.overlayReady() == 0, "no-fix must not accept an overlay");
    c.pf.setOverlayEnabled(false);
    m.clock_valid = true;
    m.hour = 23; m.minute = 59;
    m.ride_valid = true; m.trip_km = 123456; m.elapsed_seconds = 123456;
    c.shot(m, "route_plain");
    c.end();
}
void runFallback()
{
    std::vector<uint16_t> expected;
    for (int test = 0; test < 2; ++test)
    {
        Canvas c;
        c.outDir = outputBase / "diagnostics";
        c.init(true);
        Model m = makeRideModel();
        m.settings.orientation = test == 0 ? OrientationMode::NorthUp : OrientationMode::HeadingUp;
        c.pf.setOverlayHeadingUpFallback(test == 1);
        c.update(m);
        expect(CommandType::None, c.ui.handleInput(tap(Key::Key3)), "up ends splash");
        c.update(m);
        expect(CommandType::None, c.ui.handleInput(tap(Key::Key0)), "right enters route");
        c.shot(m, test == 0 ? "route_north_expected" : "route_fallback");
        if (test == 0)
            expected = c.pf.framebuffer();
        else
        {
            check(c.pf.overlayRequests() > 0 && expected == c.pf.framebuffer(),
                  "returned heading_up=false overlay pixels match explicit north-up frame");
            m.heading_deg = 124.0f;
            const auto requests = c.pf.overlayRequests();
            c.update(m);
            check(c.pf.overlayRequests() == requests, "north-up fallback skips heading-only map update");
        }
        c.end();
    }
}
}

int main(int argc, char **argv)
{
    std::string out = "out";
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--out-dir") == 0 && i + 1 < argc)
            out = argv[++i];
        else
        {
            std::printf("usage: %s [--out-dir DIR]\n", argv[0]);
            return 2;
        }
    }
    std::error_code ec;
    outputBase = fs::path(out);
    fs::create_directories(outputBase, ec);
    if (ec || !fs::is_directory(outputBase))
    {
        std::printf("[FAIL] cannot create output directory\n");
        return 2;
    }
    run();
    runNoFix();
    runFallback();
    if (failures)
    {
        std::printf("[FAIL] %d portrait check(s) failed\n", failures);
        return 1;
    }
    std::printf("[OK] portrait 240x320 render and five-key checks passed\n");
    return 0;
}
