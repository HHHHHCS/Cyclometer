// High-contrast monochrome LVGL 8.4 cycling-computer HMI (240x320 portrait).
//
// Only paper white and ink black exist in the palette.  The map and splash
// canvases are software-rasterised and hard-thresholded to strict black/white;
// LVGL text/rounded-edge antialiasing is normalised to chroma-free neutral
// RGB565 levels in the flush path (so presented pixels always have R == G == B).

#include "lvgl_ui.hpp"

#include "lvgl.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <utility>
#include <vector>

namespace Hmi::Ui
{
namespace
{
// -----------------------------------------------------------------------------
// Palette and fixed geometry
// -----------------------------------------------------------------------------
namespace Colour
{
constexpr uint32_t kInk = 0x000000;
constexpr uint32_t kPaper = 0xFFFFFF;
} // namespace Colour

constexpr int kScreenW = 240;
constexpr int kScreenH = 320;
constexpr int kTopbarH = 48;
constexpr int kFooterY = 276;
constexpr int kSplashMs = 1250;
constexpr int kMapThrottleMs = 250;
constexpr std::array<uint8_t, 4> kBrightnessLevels = {40, 60, 80, 100};

// LVGL renders into a PSRAM-backed strip; only 40 lines are ever needed.
constexpr uint32_t kDrawBufPixels = static_cast<uint32_t>(kScreenW) * 40u;

// Map canvases (the larger buffer is reused by both pages).
constexpr int kRideMapW = 220;
constexpr int kRideMapH = 76;
constexpr int kRouteMapW = 220;
constexpr int kRouteMapH = 146;
constexpr int kMaxMapW = kRouteMapW;
constexpr int kMaxMapH = kRouteMapH;

// Splash artwork canvas.
constexpr int kSplashArtW = 120;
constexpr int kSplashArtH = 102;
constexpr int kSplashBarW = 152;
constexpr int kSplashBarInnerW = kSplashBarW - 2;
constexpr int kSpeedBarInnerW = 194; // 196 px outlined track minus its 1 px borders

const lv_font_t *const kF12 = &lv_font_montserrat_12;
const lv_font_t *const kF14 = &lv_font_montserrat_14;
const lv_font_t *const kF16 = &lv_font_montserrat_16;
const lv_font_t *const kF18 = &lv_font_montserrat_18;
const lv_font_t *const kF20 = &lv_font_montserrat_20;
const lv_font_t *const kF24 = &lv_font_montserrat_24;
const lv_font_t *const kF40 = &lv_font_montserrat_40;
constexpr lv_coord_t kBrandLetterSpace = 0;

constexpr float kPi = 3.14159265358979323846f;

lv_color_t lvHex(uint32_t rgb)
{
    return lv_color_hex(rgb);
}

// -----------------------------------------------------------------------------
// Small RGB565 software rasteriser (native, non-byte-swapped pixels)
// -----------------------------------------------------------------------------
constexpr uint16_t kInk565 = 0x0000;
constexpr uint16_t kPaper565 = 0xFFFF;

// 8-bit luminance from a native RGB565 pixel using bit-replicated channels.
inline uint8_t luma565(uint16_t c)
{
    const int r5 = (c >> 11) & 31, g6 = (c >> 5) & 63, b5 = c & 31;
    const int r = (r5 << 3) | (r5 >> 2);
    const int g = (g6 << 2) | (g6 >> 4);
    const int b = (b5 << 3) | (b5 >> 2);
    return static_cast<uint8_t>((r * 77 + g * 150 + b * 29) >> 8);
}

// RGB565 has more green than red/blue bits, so an arbitrary LVGL alpha blend
// of white and black can expand to slightly tinted RGB888 values.  This LUT
// maps each luminance to the nearest RGB565 code whose 8-bit expansion has
// R == G == B exactly.  Flush normalisation uses it so text/rounded-edge
// antialiasing stays chroma-free while the palette remains ink + paper only.
std::array<uint16_t, 256> makeNeutralGrayLut()
{
    std::array<uint16_t, 256> lut{};
    for (int y = 0; y < 256; ++y)
    {
        int bestDist = 1 << 20;
        uint16_t best = 0;
        for (int r5 = 0; r5 < 32; ++r5)
        {
            const int r8 = (r5 << 3) | (r5 >> 2);
            const int dist = std::abs(r8 - y);
            if (dist >= bestDist)
                continue;
            for (int g6 = 0; g6 < 64; ++g6)
            {
                const int g8 = (g6 << 2) | (g6 >> 4);
                if (g8 == r8)
                {
                    bestDist = dist;
                    best = static_cast<uint16_t>((r5 << 11) | (g6 << 5) | r5);
                    break;
                }
            }
        }
        lut[y] = best;
    }
    return lut;
}

struct Bitmap
{
    int w = 0;
    int h = 0;
    uint16_t *px = nullptr;

    bool inside(int x, int y) const
    {
        return x >= 0 && y >= 0 && x < w && y < h;
    }

    // Alpha is a float in [0,1]; blending happens directly in 5/6-bit channels.
    void blend(int x, int y, uint16_t c, float a)
    {
        if (a <= 0.0f || !inside(x, y))
            return;
        uint16_t &d = px[y * w + x];
        if (a >= 0.998f)
        {
            d = c;
            return;
        }
        const int dr = (d >> 11) & 31, dg = (d >> 5) & 63, db = d & 31;
        const int sr = (c >> 11) & 31, sg = (c >> 5) & 63, sb = c & 31;
        const int r = static_cast<int>(dr + (sr - dr) * a + 0.5f);
        const int g = static_cast<int>(dg + (sg - dg) * a + 0.5f);
        const int b = static_cast<int>(db + (sb - db) * a + 0.5f);
        d = static_cast<uint16_t>((r << 11) | (g << 5) | b);
    }
};

// Canvas artwork must contain strictly pure ink/paper pixels: no gray survives.
void thresholdBitmap(Bitmap &bm)
{
    const size_t count = static_cast<size_t>(bm.w) * static_cast<size_t>(bm.h);
    for (size_t i = 0; i < count; ++i)
        bm.px[i] = luma565(bm.px[i]) >= 128 ? kPaper565 : kInk565;
}

// Anti-aliased capsule with round caps.  width is the full stroke width in px.
void drawCapsule(Bitmap &bm, float x1, float y1, float x2, float y2, float width, uint16_t colour, float alpha)
{
    const float half = width * 0.5f;
    const float pad = half + 1.0f;
    int ix0 = static_cast<int>(std::floor(std::min(x1, x2) - pad));
    int ix1 = static_cast<int>(std::ceil(std::max(x1, x2) + pad));
    int iy0 = static_cast<int>(std::floor(std::min(y1, y2) - pad));
    int iy1 = static_cast<int>(std::ceil(std::max(y1, y2) + pad));
    ix0 = std::max(ix0, 0);
    iy0 = std::max(iy0, 0);
    ix1 = std::min(ix1, bm.w - 1);
    iy1 = std::min(iy1, bm.h - 1);
    if (ix0 > ix1 || iy0 > iy1 || alpha <= 0.0f)
        return;

    const float dx = x2 - x1;
    const float dy = y2 - y1;
    const float len2 = dx * dx + dy * dy;
    const float invLen2 = len2 > 1e-8f ? 1.0f / len2 : 0.0f;
    for (int y = iy0; y <= iy1; ++y)
    {
        const float py = static_cast<float>(y);
        for (int x = ix0; x <= ix1; ++x)
        {
            const float px = static_cast<float>(x);
            float t = 0.0f;
            if (invLen2 > 0.0f)
            {
                t = ((px - x1) * dx + (py - y1) * dy) * invLen2;
                t = std::max(0.0f, std::min(1.0f, t));
            }
            const float ex = px - (x1 + t * dx);
            const float ey = py - (y1 + t * dy);
            const float cov = half + 0.5f - std::sqrt(ex * ex + ey * ey);
            if (cov > 0.0f)
                bm.blend(x, y, colour, alpha * (cov >= 1.0f ? 1.0f : cov));
        }
    }
}

void drawArc(Bitmap &bm, float cx, float cy, float r, float startDeg, float endDeg, float width, uint16_t colour,
             float alpha, float stepDeg = 3.0f)
{
    const float step = stepDeg > 0.1f ? stepDeg : 3.0f;
    for (float a = startDeg; a < endDeg - 0.05f; a += step)
    {
        const float b = std::min(a + step, endDeg);
        const float ra = a * kPi / 180.0f;
        const float rb = b * kPi / 180.0f;
        drawCapsule(bm, cx + r * std::cos(ra), cy + r * std::sin(ra), cx + r * std::cos(rb), cy + r * std::sin(rb), width,
                    colour, alpha);
    }
}

void fillCircle(Bitmap &bm, float cx, float cy, float r, uint16_t colour, float alpha)
{
    if (r <= 0.0f || alpha <= 0.0f)
        return;
    const int ix0 = std::max(0, static_cast<int>(std::floor(cx - r - 1.0f)));
    const int ix1 = std::min(bm.w - 1, static_cast<int>(std::ceil(cx + r + 1.0f)));
    const int iy0 = std::max(0, static_cast<int>(std::floor(cy - r - 1.0f)));
    const int iy1 = std::min(bm.h - 1, static_cast<int>(std::ceil(cy + r + 1.0f)));
    for (int y = iy0; y <= iy1; ++y)
    {
        const float ey = static_cast<float>(y) - cy;
        for (int x = ix0; x <= ix1; ++x)
        {
            const float ex = static_cast<float>(x) - cx;
            const float cov = r + 0.5f - std::sqrt(ex * ex + ey * ey);
            if (cov > 0.0f)
                bm.blend(x, y, colour, alpha * (cov >= 1.0f ? 1.0f : cov));
        }
    }
}

void strokeCircle(Bitmap &bm, float cx, float cy, float r, float width, uint16_t colour, float alpha)
{
    const float half = width * 0.5f;
    const float outer = r + half + 1.0f;
    const int ix0 = std::max(0, static_cast<int>(std::floor(cx - outer)));
    const int ix1 = std::min(bm.w - 1, static_cast<int>(std::ceil(cx + outer)));
    const int iy0 = std::max(0, static_cast<int>(std::floor(cy - outer)));
    const int iy1 = std::min(bm.h - 1, static_cast<int>(std::ceil(cy + outer)));
    for (int y = iy0; y <= iy1; ++y)
    {
        const float ey = static_cast<float>(y) - cy;
        for (int x = ix0; x <= ix1; ++x)
        {
            const float ex = static_cast<float>(x) - cx;
            const float diff = std::fabs(std::sqrt(ex * ex + ey * ey) - r);
            const float cov = half + 0.5f - diff;
            if (cov > 0.0f)
                bm.blend(x, y, colour, alpha * (cov >= 1.0f ? 1.0f : cov));
        }
    }
}

void drawDashedCircle(Bitmap &bm, float cx, float cy, float r, float width, uint16_t colour, float alpha,
                      float periodDeg = 12.0f, float duty = 0.55f)
{
    for (float a = 0.0f; a < 360.0f; a += periodDeg)
        drawArc(bm, cx, cy, r, a, std::min(a + periodDeg * duty, 360.0f), width, colour, alpha, 2.0f);
}

// -----------------------------------------------------------------------------
// Model interpretation shared by widgets and map renderer
// -----------------------------------------------------------------------------
struct Capabilities
{
    bool gnss = false;
    bool fix = false;
    bool speed = false;
    bool heading = false;
    bool altitude = false;
    bool position = false;
    bool ride = false;
    bool clock = false;
};

Capabilities capabilitiesOf(const Model &m)
{
    Capabilities c;
    c.gnss = m.gnss_valid;
    c.fix = m.gnss_valid && m.fix != FixState::NoFix;
    c.speed = c.fix && std::isfinite(m.speed_kph);
    c.heading = c.fix && m.heading_valid && std::isfinite(m.heading_deg);
    c.altitude = m.altitude_valid && std::isfinite(m.altitude_m);
    c.position = c.fix && m.position_valid;
    c.ride = m.ride_valid && std::isfinite(m.trip_km) && m.trip_km >= 0.0;
    c.clock = m.clock_valid;
    return c;
}

bool trackUsable(const Model &m, const Capabilities &c)
{
    if (!c.position || m.track.empty())
        return false;
    const TrackPoint &back = m.track.back();
    return std::isfinite(back.latitude) && std::isfinite(back.longitude);
}

bool headingUpEnabled(const Model &m, const Capabilities &c)
{
    return m.settings.orientation == OrientationMode::HeadingUp && c.heading;
}

int headingDegrees(float deg)
{
    if (!std::isfinite(deg))
        return 0;
    float d = std::fmod(deg, 360.0f);
    if (d < 0.0f)
        d += 360.0f;
    int v = static_cast<int>(std::lround(d)) % 360;
    if (v < 0)
        v += 360;
    return v;
}

// "GPS 3D" / "GPS 2D" / "GPS --".  Only the no-fix state is inverted (ink
// capsule, paper text); 2D and 3D are both paper capsules with ink text.
void gpsAppearance(const Model &m, const Capabilities &c, const char *&text, bool &inverted)
{
    if (!c.fix)
    {
        text = "GPS --";
        inverted = true;
    }
    else if (m.fix == FixState::Fix2D)
    {
        text = "GPS 2D";
        inverted = false;
    }
    else
    {
        text = "GPS 3D";
        inverted = false;
    }
}

// Right-hand map pill: HDG 087°, NO HDG or NO FIX.  NO FIX is shown as an
// inverted ink pill with paper text; the others stay paper with ink text.
void mapStatusAppearance(const Model &m, const Capabilities &c, char *buf, size_t cap, bool &inverted)
{
    if (!c.fix)
    {
        std::snprintf(buf, cap, "NO FIX");
        inverted = true;
    }
    else if (!c.heading)
    {
        std::snprintf(buf, cap, "NO HDG");
        inverted = false;
    }
    else
    {
        std::snprintf(buf, cap, "HDG %03d\xC2\xB0", headingDegrees(m.heading_deg));
        inverted = false;
    }
}

// -----------------------------------------------------------------------------
// Map rendering: gradient -> 1bpp overlay -> faint grid / radar -> track -> marker
// -----------------------------------------------------------------------------
struct MapProjection
{
    float cx = 0.0f;
    float cy = 0.0f;
    float scale = 1.0f; // uniform px per metre
    double cosT = 1.0;
    double sinT = 0.0;

    void worldToScreen(double east, double north, float &sx, float &sy) const
    {
        const double rx = east * cosT - north * sinT;
        const double ry = -(east * sinT + north * cosT);
        sx = cx + static_cast<float>(rx * scale);
        sy = cy + static_cast<float>(ry * scale);
    }
};

bool overlayUsable(const MapOverlay *overlay, int w, int h)
{
    if (!overlay || overlay->state != 1 || overlay->width_px != w || overlay->height_px != h)
        return false;
    const size_t rowBytes = static_cast<size_t>((w + 7) / 8);
    if (overlay->width_px == 0 || overlay->height_px == 0)
        return false;
    return overlay->pixels.size() >= rowBytes * static_cast<size_t>(h);
}

void drawOverlayRoads(Bitmap &bm, const MapOverlay &overlay)
{
    const uint16_t road = kInk565; // thin ink roads on the paper-white map
    const size_t rowBytes = static_cast<size_t>((bm.w + 7) / 8);
    for (int y = 0; y < bm.h; ++y)
    {
        const uint8_t *row = overlay.pixels.data() + rowBytes * static_cast<size_t>(y);
        for (int x = 0; x < bm.w; ++x)
        {
            // 1bpp rows, LSB first inside each byte: bit 0 is the left-most
            // pixel of the byte.  OfflineMapService packs its payload with
            // `1u << (x % 8)`, so this matches the real road overlay bit order.
            if ((row[x >> 3] & static_cast<uint8_t>(1u << (x & 7))) != 0u)
                bm.px[y * bm.w + x] = road;
        }
    }
}

// Dashed straight stroke made of ink capsules.  Used by the sparse grid and
// standby reticle so those overlays never rely on gray/alpha shading.
void drawDashedCapsule(Bitmap &bm, float x1, float y1, float x2, float y2, float width, uint16_t colour,
                       float dashLen, float gapLen, float alpha)
{
    const float dx = x2 - x1;
    const float dy = y2 - y1;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 0.01f || dashLen <= 0.0f)
        return;
    const float ux = dx / len;
    const float uy = dy / len;
    const float period = dashLen + std::max(0.0f, gapLen);
    for (float s = 0.0f; s < len; s += period)
    {
        const float e = std::min(s + dashLen, len);
        drawCapsule(bm, x1 + ux * s, y1 + uy * s, x1 + ux * e, y1 + uy * e, width, colour, alpha);
    }
}

// Sparse ink dashes (no gray) for the procedural world grid.
void drawWorldGrid(Bitmap &bm, const MapProjection &proj)
{
    const float spacingPx = 32.0f;
    const double diag = std::sqrt(static_cast<double>(bm.w) * bm.w + static_cast<double>(bm.h) * bm.h);
    const int n = static_cast<int>(std::ceil((diag * 0.5f) / spacingPx)) + 1;
    const double spacingM = static_cast<double>(spacingPx) / static_cast<double>(proj.scale);
    const double halfLen = (diag * 0.5 + 10.0) / static_cast<double>(proj.scale);

    for (int k = -n; k <= n; ++k)
    {
        const double fixed = static_cast<double>(k) * spacingM;
        float ax, ay, bx, by;
        proj.worldToScreen(fixed, -halfLen, ax, ay);
        proj.worldToScreen(fixed, halfLen, bx, by);
        drawDashedCapsule(bm, ax, ay, bx, by, 1.0f, kInk565, 4.0f, 6.0f, 1.0f);
        proj.worldToScreen(-halfLen, fixed, ax, ay);
        proj.worldToScreen(halfLen, fixed, bx, by);
        drawDashedCapsule(bm, ax, ay, bx, by, 1.0f, kInk565, 4.0f, 6.0f, 1.0f);
    }
    // Sparse intersection dots, still pure ink, give the grid some map-like texture.
    for (int ke = -n; ke <= n; ++ke)
    {
        for (int kn = -n; kn <= n; ++kn)
        {
            float x, y;
            proj.worldToScreen(static_cast<double>(ke) * spacingM, static_cast<double>(kn) * spacingM, x, y);
            if (x > 2.0f && x < bm.w - 2.0f && y > 2.0f && y < bm.h - 2.0f)
                fillCircle(bm, x, y, 1.4f, kInk565, 1.0f);
        }
    }
}

// Restrained standby scope used only when there is neither track nor overlay:
// ink dashed range rings, dashed crosshair, small solid ticks and a hollow
// reticle on a paper-white field.  It is not a position marker.
void drawRadarScope(Bitmap &bm)
{
    const float cx = bm.w * 0.5f;
    const float cy = bm.h * 0.5f;
    const float maxR = std::min(cx, cy) - 6.0f;

    for (int i = 3; i >= 1; --i)
    {
        const float r = maxR * static_cast<float>(i) / 3.0f;
        drawDashedCircle(bm, cx, cy, r, 1.0f, kInk565, 1.0f, 14.0f, 0.52f);
    }
    drawDashedCircle(bm, cx, cy, maxR * 1.36f, 1.0f, kInk565, 1.0f, 10.0f, 0.50f);
    drawDashedCapsule(bm, 0.0f, cy, static_cast<float>(bm.w - 1), cy, 1.0f, kInk565, 4.0f, 7.0f, 1.0f);
    drawDashedCapsule(bm, cx, 0.0f, cx, static_cast<float>(bm.h - 1), 1.0f, kInk565, 4.0f, 7.0f, 1.0f);

    const int spacing = 16;
    for (int k = 1; k * spacing < bm.w; ++k)
    {
        for (int sign = -1; sign <= 1; sign += 2)
        {
            const float x = cx + static_cast<float>(sign * k * spacing);
            if (x > 2.0f && x < bm.w - 2.0f)
                drawCapsule(bm, x, cy - 2.0f, x, cy + 2.0f, 1.0f, kInk565, 1.0f);
        }
    }
    for (int k = 1; k * spacing < bm.h; ++k)
    {
        for (int sign = -1; sign <= 1; sign += 2)
        {
            const float y = cy + static_cast<float>(sign * k * spacing);
            if (y > 2.0f && y < bm.h - 2.0f)
                drawCapsule(bm, cx - 2.0f, y, cx + 2.0f, y, 1.0f, kInk565, 1.0f);
        }
    }
    strokeCircle(bm, cx, cy, 5.2f, 1.4f, kInk565, 1.0f);
    fillCircle(bm, cx, cy, 1.6f, kInk565, 1.0f);
}

void drawTrackAndMarker(Bitmap &bm, const Model &m, const MapProjection &proj)
{
    const TrackPoint &origin = m.track.back();
    const double metersPerLat = 110540.0;
    const double metersPerLon = 111320.0 * std::max(0.02, std::cos(origin.latitude * static_cast<double>(kPi) / 180.0));

    auto screenPoint = [&](const TrackPoint &p, float &sx, float &sy) -> bool
    {
        if (!std::isfinite(p.latitude) || !std::isfinite(p.longitude))
            return false;
        const double east = (p.longitude - origin.longitude) * metersPerLon;
        const double north = (p.latitude - origin.latitude) * metersPerLat;
        proj.worldToScreen(east, north, sx, sy);
        return true;
    };

    // Pass 0: a wider paper-white casing erases grid/road ink under the route.
    // Pass 1: the thick ink route sits on top, clearly heavier than 1 px roads.
    for (int pass = 0; pass < 2; ++pass)
    {
        bool havePrev = false;
        float px = 0.0f, py = 0.0f;
        for (const TrackPoint &p : m.track)
        {
            float sx, sy;
            if (!screenPoint(p, sx, sy))
            {
                havePrev = false;
                continue;
            }
            if (havePrev)
            {
                if (pass == 0)
                    drawCapsule(bm, px, py, sx, sy, 6.4f, kPaper565, 1.0f); // white casing
                else
                    drawCapsule(bm, px, py, sx, sy, 2.6f, kInk565, 1.0f); // ink route core
            }
            havePrev = true;
            px = sx;
            py = sy;
        }
    }

    // Hollow start point: paper halo + small ink dot.
    float firstX, firstY;
    if (screenPoint(m.track.front(), firstX, firstY))
    {
        fillCircle(bm, firstX, firstY, 4.0f, kPaper565, 1.0f);
        fillCircle(bm, firstX, firstY, 2.2f, kInk565, 1.0f);
    }

    // Position marker: paper halo, ink outer ring, paper inner ring, ink core.
    const float cx = proj.cx;
    const float cy = proj.cy;
    fillCircle(bm, cx, cy, 9.6f, kPaper565, 1.0f);
    fillCircle(bm, cx, cy, 7.4f, kInk565, 1.0f);
    fillCircle(bm, cx, cy, 5.6f, kPaper565, 1.0f);
    fillCircle(bm, cx, cy, 3.0f, kInk565, 1.0f);
}

void renderMap(uint16_t *dst, int w, int h, const Model &m, const MapOverlay *overlay)
{
    Bitmap bm{w, h, dst};
    for (int i = 0; i < w * h; ++i)
        dst[i] = kPaper565;

    const Capabilities caps = capabilitiesOf(m);
    const bool hasTrack = trackUsable(m, caps);
    const bool hasOverlay = overlayUsable(overlay, w, h);

    if (hasOverlay)
        drawOverlayRoads(bm, *overlay);

    if (!hasTrack)
    {
        if (!hasOverlay)
            drawRadarScope(bm);
        thresholdBitmap(bm);
        return;
    }

    const TrackPoint &origin = m.track.back();
    const double metersPerLat = 110540.0;
    const double metersPerLon = 111320.0 * std::max(0.02, std::cos(origin.latitude * static_cast<double>(kPi) / 180.0));
    // A usable overlay is authoritative for orientation: its heading_up flag
    // describes how the service rendered the road bitmap.  Only when there is
    // no overlay do we fall back to the locally requested heading-up condition.
    // A NORTH_UP fallback (overlay.heading_up == false) keeps track and marker
    // north-up as well, so they stay aligned with the returned road bitmap.
    const bool headingUp = hasOverlay ? (overlay->heading_up && caps.heading) : headingUpEnabled(m, caps);
    const double rotation = headingUp ? static_cast<double>(headingDegrees(m.heading_deg)) : 0.0;
    const double theta = rotation * static_cast<double>(kPi) / 180.0;
    const double cosT = std::cos(theta);
    const double sinT = std::sin(theta);

    // First pass: rotated world-space extents relative to the current (last) point.
    double extLeft = 0.0, extRight = 0.0, extUp = 0.0, extDown = 0.0;
    for (const TrackPoint &p : m.track)
    {
        if (!std::isfinite(p.latitude) || !std::isfinite(p.longitude))
            continue;
        const double east = (p.longitude - origin.longitude) * metersPerLon;
        const double north = (p.latitude - origin.latitude) * metersPerLat;
        const double rx = east * cosT - north * sinT;
        const double ry = -(east * sinT + north * cosT);
        if (rx < 0.0)
            extLeft = std::max(extLeft, -rx);
        else
            extRight = std::max(extRight, rx);
        if (ry < 0.0)
            extUp = std::max(extUp, -ry);
        else
            extDown = std::max(extDown, ry);
    }

    MapProjection proj;
    proj.cx = w * 0.5f;
    proj.cy = h * 0.5f;
    proj.cosT = cosT;
    proj.sinT = sinT;

    // Uniform zoom (same px/m in both axes), auto-fitted so the whole recorded
    // track stays visible around the fixed current-position marker.
    const float availLeft = proj.cx - 18.0f;
    const float availRight = w - proj.cx - 18.0f;
    const float availTop = proj.cy - 26.0f;
    const float availBottom = h - proj.cy - 18.0f;
    float scale = 2.4f;
    if (extLeft > 0.01)
        scale = std::min(scale, static_cast<float>(availLeft / extLeft));
    if (extRight > 0.01)
        scale = std::min(scale, static_cast<float>(availRight / extRight));
    if (extUp > 0.01)
        scale = std::min(scale, static_cast<float>(availTop / extUp));
    if (extDown > 0.01)
        scale = std::min(scale, static_cast<float>(availBottom / extDown));
    if (!(scale > 0.002f))
        scale = 0.002f;
    proj.scale = scale;

    if (!hasOverlay)
        drawWorldGrid(bm, proj);
    drawTrackAndMarker(bm, m, proj);
    // Canvas buffers are committed as strict ink/paper (no gray, no chroma).
    thresholdBitmap(bm);
}

// -----------------------------------------------------------------------------
// Splash emblem artwork (rendered once into a PSRAM canvas)
// -----------------------------------------------------------------------------
void renderSplashArt(uint16_t *dst, int w, int h)
{
    Bitmap bm{w, h, dst};
    for (int i = 0; i < w * h; ++i)
        dst[i] = kPaper565;

    const float cx = 60.0f;
    const float cy = 51.0f;
    const float discR = 35.0f;

    // Paper field, outer ink ring, solid ink disc with a fine paper inset line.
    strokeCircle(bm, cx, cy, 42.0f, 1.2f, kInk565, 1.0f);
    fillCircle(bm, cx, cy, discR, kInk565, 1.0f);
    strokeCircle(bm, cx, cy, discR - 2.0f, 1.0f, kPaper565, 1.0f);

    // White dial track + bold white progress arc (~262 degrees, gap at bottom).
    const float ringR = 27.3f;
    strokeCircle(bm, cx, cy, ringR, 1.4f, kPaper565, 1.0f);
    drawArc(bm, cx, cy, ringR, 139.0f, 400.0f, 3.4f, kPaper565, 1.0f, 2.2f);
    {
        const float a = 139.0f * kPi / 180.0f;
        fillCircle(bm, cx + ringR * std::cos(a), cy + ringR * std::sin(a), 1.8f, kPaper565, 1.0f);
    }

    // Inner paper hairline and white pulse glyph.
    strokeCircle(bm, cx, cy, 20.0f, 1.1f, kPaper565, 1.0f);
    struct P
    {
        float x;
        float y;
    };
    const P pulse[] = {{-12.5f, 1.5f}, {-6.0f, 1.5f}, {-3.15f, -6.0f}, {0.6f, 6.75f},
                       {3.6f, -0.9f},  {6.15f, 1.5f},  {12.5f, 1.5f}};
    for (size_t i = 0; i + 1 < sizeof(pulse) / sizeof(pulse[0]); ++i)
        drawCapsule(bm, cx + pulse[i].x, cy + pulse[i].y, cx + pulse[i + 1].x, cy + pulse[i + 1].y, 2.0f,
                    kPaper565, 1.0f);
    fillCircle(bm, cx + pulse[0].x, cy + pulse[0].y, 1.8f, kPaper565, 1.0f);
    fillCircle(bm, cx + pulse[6].x, cy + pulse[6].y, 1.8f, kPaper565, 1.0f);

    // Artwork is committed as strict ink/paper, no gray or chroma survives.
    thresholdBitmap(bm);
}

// -----------------------------------------------------------------------------
// LVGL helper functions
// -----------------------------------------------------------------------------
void clearInteractionFlags(lv_obj_t *obj)
{
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLL_ELASTIC);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLL_MOMENTUM);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLL_CHAIN);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLL_ON_FOCUS);
}

lv_obj_t *makeBare(lv_obj_t *parent)
{
    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_remove_style_all(obj);
    clearInteractionFlags(obj);
    lv_obj_set_scrollbar_mode(obj, LV_SCROLLBAR_MODE_OFF);
    return obj;
}

lv_obj_t *makePanel(lv_obj_t *parent, int x, int y, int w, int h, int radius, uint32_t bgTop, uint32_t bgBottom,
                    uint32_t border, int borderWidth)
{
    lv_obj_t *obj = makeBare(parent);
    lv_obj_set_pos(obj, x, y);
    lv_obj_set_size(obj, w, h);
    lv_obj_set_style_radius(obj, radius, 0);
    lv_obj_set_style_bg_color(obj, lvHex(bgTop), 0);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
    // The monochrome theme is deliberately flat: no gradients, no shadows.
    (void)bgBottom;
    if (borderWidth > 0)
    {
        lv_obj_set_style_border_width(obj, borderWidth, 0);
        lv_obj_set_style_border_color(obj, lvHex(border), 0);
        lv_obj_set_style_border_opa(obj, LV_OPA_COVER, 0);
    }
    return obj;
}

lv_obj_t *makeLabel(lv_obj_t *parent, const char *text, const lv_font_t *font, uint32_t colour, int letterSpace, int x,
                    int y)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_remove_style_all(label);
    clearInteractionFlags(label);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, lvHex(colour), 0);
    lv_obj_set_style_text_letter_space(label, letterSpace, 0);
    lv_obj_set_style_text_opa(label, LV_OPA_COVER, 0);
    lv_label_set_text(label, text);
    lv_obj_set_pos(label, x, y);
    return label;
}

void fitLabel(lv_obj_t *label, int x, int y, int w, lv_text_align_t align)
{
    lv_obj_set_pos(label, x, y);
    lv_obj_set_width(label, w);
    lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(label, align, 0);
}

lv_obj_t *makeDot(lv_obj_t *parent, int x, int y, int size, uint32_t colour)
{
    lv_obj_t *dot = makeBare(parent);
    lv_obj_set_pos(dot, x, y);
    lv_obj_set_size(dot, size, size);
    lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(dot, lvHex(colour), 0);
    lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
    return dot;
}

// Solid ink/paper inversion with a crisp 1 px ink outline.  Used for the
// no-fix GPS/map pills, the paused TIME card and other stateful blocks.
void applyInvertedBox(lv_obj_t *box, bool inverted)
{
    if (!box)
        return;
    lv_obj_set_style_bg_color(box, lvHex(inverted ? Colour::kInk : Colour::kPaper), 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(box, 1, 0);
    lv_obj_set_style_border_color(box, lvHex(Colour::kInk), 0);
    lv_obj_set_style_border_opa(box, LV_OPA_COVER, 0);
}

void setObjVisible(lv_obj_t *obj, bool visible, bool &state)
{
    if (state == visible)
        return;
    state = visible;
    if (visible)
        lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
}

} // namespace

// =============================================================================
// LvglUi::Impl
// =============================================================================
class LvglUi::Impl final
{
public:
    Impl() = default;
    ~Impl() { shutdown(); }

    Impl(const Impl &) = delete;
    Impl &operator=(const Impl &) = delete;

    bool initialize(Platform &platform, uint16_t width, uint16_t height);
    void update(const Model &model);
    std::optional<Command> handleInput(const InputEvent &event);
    void shutdown();

private:
    enum class Page : uint8_t
    {
        Ride = 0,
        Route = 1,
        Control = 2
    };

    struct DynLabel
    {
        lv_obj_t *obj = nullptr;
        char text[40] = {0};
        uint32_t colour = 0xFFFFFFFFu;
        const lv_font_t *font = nullptr;
    };

    struct Pill
    {
        lv_obj_t *box = nullptr;
        DynLabel label;
    };

    // --- setup helpers ---
    static void flushCb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_p);
    DynLabel bindLabel(lv_obj_t *obj, const lv_font_t *font, uint32_t colour, const char *initial);
    void setDynText(DynLabel &d, const char *text);
    void setDynColour(DynLabel &d, uint32_t colour);
    void setDynFont(DynLabel &d, const lv_font_t *font);
    Pill makePill(lv_obj_t *parent, const char *text, int x, int y, int w, int h, uint32_t textColour, int letterSpace);

    void buildUi();
    void buildTopbar();
    void buildRide();
    void buildRoute();
    void buildControl();
    void buildSplash();
    void buildFooter();

    // --- runtime helpers ---
    void advanceTick();
    void renderNow();
    void presentArea(const lv_area_t *area, lv_color_t *color_p);
    void updateSplashProgress(std::chrono::steady_clock::time_point now);
    void finishSplash();
    void showPage(Page page);
    void setNavigationMode(int mode);
    void updatePageIndicators();
    void updateFooter();
    void applyRowStyles();
    void applyEditStyles();
    void prepareMapForPage(Page page);
    void setSpeedBarWidth(int w);
    void setHintVisible(lv_obj_t *hint, bool visible, bool &state);
    void selectRow(int delta);
    void beginEdit();
    void finishEdit(bool commit);
    void adjustValue(int delta);
    std::optional<Command> commitCommand();
    std::optional<Command> cycleOrientation(int delta);
    Ui::Model buildRenderModel(const Ui::Model &model) const;
    void updateCommandButtons(const Model &model, const Capabilities &caps);

    void updateAll(const Model &model, std::chrono::steady_clock::time_point now);
    void updateTopbar(const Model &model, const Capabilities &caps);
    void updateRide(const Model &model, const Capabilities &caps);
    void updateRoute(const Model &model, const Capabilities &caps);
    void updateControl(const Model &model);
    void detectMapChanges(const Model &model);
    void updateMap(std::chrono::steady_clock::time_point now, const Model &model);

    // --- platform / LVGL plumbing ---
    Platform *platform_ = nullptr;
    uint16_t width_ = 0;
    uint16_t height_ = 0;

    lv_disp_draw_buf_t draw_buf_{};
    lv_disp_drv_t disp_drv_{};
    lv_disp_t *disp_ = nullptr;
    lv_obj_t *screen_ = nullptr;

    void *draw_mem_ = nullptr;
    void *map_mem_ = nullptr;
    void *splash_mem_ = nullptr;

    std::chrono::steady_clock::time_point last_tick_{};
    bool has_tick_ = false;

    enum class NavMode : uint8_t { Browse, Edit, ResetConfirm };
    using LUI_MODE = NavMode;
    enum class ControlRow : uint8_t { Brightness = 0, AutoDim = 1, Orientation = 2 };

    Page page_ = Page::Ride;
    NavMode nav_mode_ = NavMode::Browse;
    bool editing_ = false;
    bool splash_active_ = false;
    std::chrono::steady_clock::time_point splash_start_{};
    int splash_bar_w_ = -1;

    // Pages / top bar
    lv_obj_t *topbar_ = nullptr;
    lv_obj_t *page_dots_[3] = {nullptr, nullptr, nullptr};
    lv_obj_t *gps_box_ = nullptr;
    lv_obj_t *gps_dot_ = nullptr;
    uint32_t gps_dot_colour_ = 0xFFFFFFFFu;
    int gps_inverted_state_ = -1;
    DynLabel gps_label_;
    DynLabel clock_label_;
    lv_obj_t *ride_page_ = nullptr;
    lv_obj_t *route_page_ = nullptr;
    lv_obj_t *control_page_ = nullptr;
    lv_obj_t *splash_layer_ = nullptr;
    lv_obj_t *splash_canvas_ = nullptr;
    lv_obj_t *splash_bar_fill_ = nullptr;

    // RIDE page
    DynLabel speed_value_;
    lv_obj_t *speed_dot_ = nullptr;
    lv_obj_t *speed_bar_fill_ = nullptr;
    int speed_bar_w_ = -1;
    DynLabel dist_value_;
    DynLabel time_value_;
    DynLabel time_title_;
    lv_obj_t *time_card_ = nullptr;
    lv_obj_t *time_dot_ = nullptr;
    bool time_dot_visible_ = false;
    int time_paused_state_ = -1;
    DynLabel alt_value_;
    lv_obj_t *ride_card_ = nullptr;
    lv_obj_t *ride_clip_ = nullptr;
    Pill ride_status_pill_;
    int ride_status_inverted_state_ = -1;
    lv_obj_t *ride_hint_ = nullptr;
    bool ride_hint_visible_ = false;
    lv_obj_t *ride_pause_btn_ = nullptr;
    DynLabel ride_pause_label_;
    lv_obj_t *ride_reset_btn_ = nullptr;
    DynLabel ride_reset_label_;
    bool ride_pause_visible_ = true;
    bool ride_reset_visible_ = true;
    bool control_list_visible_ = true;
    bool edit_panel_visible_ = false;

    // ROUTE page
    lv_obj_t *route_card_ = nullptr;
    lv_obj_t *route_clip_ = nullptr;
    Pill route_status_pill_;
    int route_status_inverted_state_ = -1;
    lv_obj_t *route_hint_ = nullptr;
    bool route_hint_visible_ = false;
    DynLabel route_heading_;
    DynLabel route_altitude_;
    DynLabel route_trip_;

    // CONTROL page
    lv_obj_t *control_rows_[3] = {nullptr, nullptr, nullptr};
    lv_obj_t *control_indicators_[3] = {nullptr, nullptr, nullptr};
    lv_obj_t *control_labels_[3] = {nullptr, nullptr, nullptr};
    lv_obj_t *control_value_objs_[3] = {nullptr, nullptr, nullptr};
    DynLabel control_values_[3];
    int selected_row_ = 0;
    int applied_row_ = -1;
    Settings applied_settings_{};
    Settings preview_settings_{};
    lv_obj_t *edit_panel_ = nullptr;
    DynLabel edit_label_;
    DynLabel edit_value_;
    lv_obj_t *footer_left_ = nullptr;
    lv_obj_t *footer_right_ = nullptr;
    lv_obj_t *footer_ok_ = nullptr;
    DynLabel footer_left_text_;
    DynLabel footer_right_text_;
    DynLabel footer_ok_text_;

    // Map state
    lv_obj_t *map_canvas_ = nullptr;
    int map_active_w_ = 0;
    int map_active_h_ = 0;
    bool map_force_dirty_ = true;
    bool map_data_dirty_ = false;
    bool map_ever_drawn_ = false;
    std::chrono::steady_clock::time_point last_map_draw_{};
    bool has_prev_model_ = false;
    bool prev_heading_valid_ = false;
    float prev_heading_deg_ = 0.0f;
    bool prev_position_valid_ = false;
    bool prev_gnss_valid_ = false;
    FixState prev_fix_ = FixState::NoFix;
    OrientationMode prev_orientation_ = OrientationMode::HeadingUp;
    std::vector<TrackPoint> prev_track_;
    bool has_prev_layout_ = false;
    // Orientation of the most recently applied usable overlay.  map change
    // detection uses it to decide whether heading-only changes affect the map.
    bool last_overlay_valid_ = false;
    bool last_overlay_heading_up_ = false;

    // Luminance -> nearest exact-neutral RGB565 gray, used to strip chroma from
    // LVGL's antialiased text/rounded edges before present().
    std::array<uint16_t, 256> neutral_lut_{};
};

// -----------------------------------------------------------------------------
// DynLabel helpers
// -----------------------------------------------------------------------------
LvglUi::Impl::DynLabel LvglUi::Impl::bindLabel(lv_obj_t *obj, const lv_font_t *font, uint32_t colour,
                                              const char *initial)
{
    DynLabel d;
    d.obj = obj;
    d.font = font;
    d.colour = colour;
    d.text[0] = '\0';
    if (initial)
        std::snprintf(d.text, sizeof(d.text), "%.*s", static_cast<int>(sizeof(d.text) - 1), initial);
    return d;
}

void LvglUi::Impl::setDynText(DynLabel &d, const char *text)
{
    if (!d.obj || std::strncmp(d.text, text, sizeof(d.text)) == 0)
        return;
    std::snprintf(d.text, sizeof(d.text), "%.*s", static_cast<int>(sizeof(d.text) - 1), text ? text : "");
    lv_label_set_text(d.obj, d.text);
}

void LvglUi::Impl::setDynColour(DynLabel &d, uint32_t colour)
{
    if (!d.obj || d.colour == colour)
        return;
    d.colour = colour;
    lv_obj_set_style_text_color(d.obj, lvHex(colour), 0);
}

void LvglUi::Impl::setDynFont(DynLabel &d, const lv_font_t *font)
{
    if (!d.obj || d.font == font)
        return;
    d.font = font;
    lv_obj_set_style_text_font(d.obj, font, 0);
}

LvglUi::Impl::Pill LvglUi::Impl::makePill(lv_obj_t *parent, const char *text, int x, int y, int w, int h,
                                         uint32_t textColour, int letterSpace)
{
    Pill p;
    p.box = makeBare(parent);
    lv_obj_set_pos(p.box, x, y);
    lv_obj_set_size(p.box, w, h);
    lv_obj_set_style_radius(p.box, h / 2, 0);
    lv_obj_set_style_bg_color(p.box, lvHex(Colour::kPaper), 0);
    lv_obj_set_style_bg_opa(p.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(p.box, 1, 0);
    lv_obj_set_style_border_color(p.box, lvHex(Colour::kInk), 0);
    lv_obj_set_style_border_opa(p.box, LV_OPA_COVER, 0);
    lv_obj_t *label = makeLabel(p.box, text, kF12, textColour, letterSpace, 0, 0);
    fitLabel(label, 0, (h - 15) / 2, w, LV_TEXT_ALIGN_CENTER);
    p.label = bindLabel(label, kF12, textColour, text);
    return p;
}

// -----------------------------------------------------------------------------
// UI construction
// -----------------------------------------------------------------------------
void LvglUi::Impl::buildTopbar()
{
    topbar_ = makeBare(screen_);
    lv_obj_set_pos(topbar_, 0, 0);
    lv_obj_set_size(topbar_, kScreenW, kTopbarH);

    makeDot(topbar_, 9, 15, 6, Colour::kInk);
    makeLabel(topbar_, "CYCLOMETER", kF16, Colour::kInk, kBrandLetterSpace, 20, 9);

    // Page strip below the wordmark leaves the right side free for GPS and time.
    for (int i = 0; i < 3; ++i)
        page_dots_[i] = makeDot(topbar_, 10 + i * 18, 37, 4, Colour::kPaper);

    // Hairline separator under the shared top bar.
    makePanel(topbar_, 8, 47, 224, 1, 0, Colour::kInk, Colour::kInk, 0, 0);

    gps_box_ = makePanel(topbar_, 152, 4, 80, 24, 12, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    gps_dot_ = makeDot(gps_box_, 7, 9, 6, Colour::kInk);
    gps_dot_colour_ = Colour::kInk;
    lv_obj_t *gpsText = makeLabel(gps_box_, "", kF12, Colour::kInk, 0, 17, 4);
    fitLabel(gpsText, 17, 4, 55, LV_TEXT_ALIGN_LEFT);
    gps_label_ = bindLabel(gpsText, kF12, Colour::kInk, "");

    lv_obj_t *clock = makeLabel(topbar_, "", kF14, Colour::kInk, 0, 158, 29);
    fitLabel(clock, 158, 29, 74, LV_TEXT_ALIGN_RIGHT);
    clock_label_ = bindLabel(clock, kF14, Colour::kInk, "");
}

void LvglUi::Impl::buildRide()
{
    // Portrait: a full-width hero, then a compact two-card stats row and route.
    ride_page_ = makeBare(screen_);
    lv_obj_set_pos(ride_page_, 0, 0);
    lv_obj_set_size(ride_page_, kScreenW, kScreenH);

    lv_obj_t *speedCard = makePanel(ride_page_, 8, 52, 224, 106, 15, Colour::kInk, Colour::kInk, Colour::kInk, 0);
    makeLabel(speedCard, "SPEED", kF12, Colour::kPaper, 1, 12, 9);
    speed_dot_ = makeDot(speedCard, 206, 15, 5, Colour::kPaper);
    lv_obj_t *speedVal = makeLabel(speedCard, "--", kF40, Colour::kPaper, 0, 11, 25);
    fitLabel(speedVal, 11, 25, 124, LV_TEXT_ALIGN_LEFT);
    speed_value_ = bindLabel(speedVal, kF40, Colour::kPaper, "--");
    makeLabel(speedCard, "km/h", kF16, Colour::kPaper, 0, 151, 54);
    lv_obj_t *barTrack = makePanel(speedCard, 12, 95, 198, 4, 2, Colour::kInk, Colour::kInk, Colour::kPaper, 1);
    speed_bar_fill_ = makePanel(barTrack, 0, 0, 1, 2, 1, Colour::kPaper, Colour::kPaper, 0, 0);
    lv_obj_add_flag(speed_bar_fill_, LV_OBJ_FLAG_HIDDEN);
    speed_bar_w_ = -1;

    // Distance and timer sit side by side, leaving altitude a full-width strip.
    lv_obj_t *distCard = makePanel(ride_page_, 8, 164, 109, 62, 14, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    makeLabel(distCard, "DISTANCE", kF12, Colour::kInk, 1, 10, 8);
    lv_obj_t *distVal = makeLabel(distCard, "", kF20, Colour::kInk, 0, 10, 28);
    fitLabel(distVal, 10, 28, 94, LV_TEXT_ALIGN_LEFT);
    dist_value_ = bindLabel(distVal, kF20, Colour::kInk, "");
    lv_obj_t *distUnit = makeLabel(distCard, "km", kF12, Colour::kInk, 0, 0, 0);
    fitLabel(distUnit, 66, 44, 34, LV_TEXT_ALIGN_RIGHT);

    time_card_ = makePanel(ride_page_, 123, 164, 109, 62, 14, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    lv_obj_t *timeTitle = makeLabel(time_card_, "TIME", kF12, Colour::kInk, 1, 10, 8);
    fitLabel(timeTitle, 10, 8, 82, LV_TEXT_ALIGN_LEFT);
    time_title_ = bindLabel(timeTitle, kF12, Colour::kInk, "TIME");
    time_dot_ = makeDot(time_card_, 92, 15, 5, Colour::kPaper);
    lv_obj_add_flag(time_dot_, LV_OBJ_FLAG_HIDDEN);
    time_dot_visible_ = false;
    lv_obj_t *timeVal = makeLabel(time_card_, "", kF24, Colour::kInk, 0, 10, 27);
    fitLabel(timeVal, 10, 27, 94, LV_TEXT_ALIGN_LEFT);
    time_value_ = bindLabel(timeVal, kF24, Colour::kInk, "");

    lv_obj_t *altCard = makePanel(ride_page_, 8, 232, 224, 32, 10, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    makeLabel(altCard, "ALTITUDE", kF12, Colour::kInk, 1, 10, 8);
    lv_obj_t *altVal = makeLabel(altCard, "", kF16, Colour::kInk, 0, 142, 6);
    fitLabel(altVal, 142, 6, 66, LV_TEXT_ALIGN_RIGHT);
    alt_value_ = bindLabel(altVal, kF16, Colour::kInk, "");
    makeLabel(altCard, "m", kF12, Colour::kInk, 0, 208, 9);

    lv_obj_t *rideHeader = makeBare(speedCard);
    lv_obj_set_pos(rideHeader, 4, 2);
    lv_obj_set_size(rideHeader, 216, 20);
    makeLabel(rideHeader, "RIDE", kF12, Colour::kInk, 1, 0, 0);
    ride_pause_btn_ = makePanel(rideHeader, 72, 1, 30, 18, 7, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    lv_obj_t *pauseLabel = makeLabel(ride_pause_btn_, ">", kF14, Colour::kPaper, 0, 0, 0);
    fitLabel(pauseLabel, 0, 1, 30, LV_TEXT_ALIGN_CENTER);
    ride_pause_label_ = bindLabel(pauseLabel, kF14, Colour::kPaper, ">");
    ride_reset_btn_ = makePanel(rideHeader, 106, 1, 30, 18, 7, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    lv_obj_t *resetLabel = makeLabel(ride_reset_btn_, "0", kF14, Colour::kPaper, 0, 0, 0);
    fitLabel(resetLabel, 0, 1, 30, LV_TEXT_ALIGN_CENTER);
    ride_reset_label_ = bindLabel(resetLabel, kF14, Colour::kPaper, "0");
    ride_status_pill_ = makePill(rideHeader, "NO FIX", 138, 1, 78, 18, Colour::kPaper, 1);

    ride_card_ = makePanel(ride_page_, 8, 236, 224, 106, 14, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    makeLabel(ride_card_, "ROUTE", kF12, Colour::kInk, 1, 11, 8);
    ride_clip_ = makePanel(ride_card_, 12, 24, kRideMapW, kRideMapH, 8, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    lv_obj_set_style_clip_corner(ride_clip_, true, 0);
    lv_obj_clear_flag(ride_clip_, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    ride_hint_ = makePill(ride_card_, "SEARCHING FOR GPS", 37, 51, 146, 20, Colour::kInk, 0).box;
    lv_obj_add_flag(ride_hint_, LV_OBJ_FLAG_HIDDEN);
    ride_hint_visible_ = false;
    map_canvas_ = lv_canvas_create(ride_clip_);
    lv_obj_remove_style_all(map_canvas_);
    clearInteractionFlags(map_canvas_);
    lv_obj_set_pos(map_canvas_, 0, 0);
    lv_canvas_set_buffer(map_canvas_, map_mem_, kRideMapW, kRideMapH, LV_IMG_CF_TRUE_COLOR);
    map_active_w_ = kRideMapW;
    map_active_h_ = kRideMapH;
    // Portrait Ride keeps the hero + stats + altitude visible; the map lives
    // on the dedicated Route page after being reparented to route_clip_.
    lv_obj_add_flag(ride_card_, LV_OBJ_FLAG_HIDDEN);
}

void LvglUi::Impl::buildRoute()
{
    route_page_ = makeBare(screen_);
    lv_obj_set_pos(route_page_, 0, 0);
    lv_obj_set_size(route_page_, kScreenW, kScreenH);

    route_card_ = makePanel(route_page_, 8, 52, 224, 186, 15, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    lv_obj_t *routeTitle = makeLabel(route_card_, "ROUTE", kF12, Colour::kInk, 1, 12, 13);
    route_status_pill_ = makePill(route_card_, "NO FIX", 144, 8, 70, 20, Colour::kInk, 1);
    route_clip_ = makePanel(route_card_, 6, 6, kRouteMapW, kRouteMapH, 10, Colour::kPaper, Colour::kPaper, 0, 0);
    lv_obj_set_style_clip_corner(route_clip_, true, 0);
    lv_obj_clear_flag(route_clip_, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    // The title and status pill sit over the top of the map.
    lv_obj_move_foreground(routeTitle);
    lv_obj_move_foreground(route_status_pill_.box);
    route_hint_ = makePill(route_card_, "SEARCHING FOR GPS", 39, 80, 146, 20, Colour::kInk, 0).box;
    lv_obj_add_flag(route_hint_, LV_OBJ_FLAG_HIDDEN);
    route_hint_visible_ = false;

    // All three route metrics remain visible below the map at a glance.
    lv_obj_t *strip = makePanel(route_page_, 8, 244, 224, 26, 10, Colour::kPaper, Colour::kPaper,
                                Colour::kInk, 1);
    const int colX[3] = {4, 77, 150};
    const int colW[3] = {70, 70, 70};
    const char *titles[3] = {"HEADING", "ALTITUDE", "TRIP"};
    lv_obj_t *titleObjs[3];
    for (int i = 0; i < 3; ++i)
    {
        titleObjs[i] = makeLabel(strip, titles[i], kF12, Colour::kInk, 0, 0, 0);
        fitLabel(titleObjs[i], colX[i], 2, colW[i], LV_TEXT_ALIGN_CENTER);
    }
    makePanel(strip, 75, 4, 1, 18, 0, Colour::kInk, Colour::kInk, 0, 0);
    makePanel(strip, 148, 4, 1, 18, 0, Colour::kInk, Colour::kInk, 0, 0);

    // Keep the units on the second line so no value is clipped in 70 px.
    lv_obj_t *hVal = makeLabel(strip, "--", kF12, Colour::kInk, 0, 0, 0);
    fitLabel(hVal, colX[0], 14, colW[0], LV_TEXT_ALIGN_CENTER);
    route_heading_ = bindLabel(hVal, kF12, Colour::kInk, "--");
    lv_obj_t *aVal = makeLabel(strip, "--", kF12, Colour::kInk, 0, 0, 0);
    fitLabel(aVal, colX[1], 14, colW[1], LV_TEXT_ALIGN_CENTER);
    route_altitude_ = bindLabel(aVal, kF12, Colour::kInk, "--");
    lv_obj_t *tVal = makeLabel(strip, "--", kF12, Colour::kInk, 0, 0, 0);
    fitLabel(tVal, colX[2], 14, colW[2], LV_TEXT_ALIGN_CENTER);
    route_trip_ = bindLabel(tVal, kF12, Colour::kInk, "--");
}

void LvglUi::Impl::buildControl()
{
    control_page_ = makeBare(screen_);
    lv_obj_set_pos(control_page_, 0, 0);
    lv_obj_set_size(control_page_, kScreenW, kScreenH);

    makeLabel(control_page_, "CONTROL", kF20, Colour::kInk, 1, 12, 52);
    lv_obj_t *sub = makeLabel(control_page_, "UP/DN SELECT", kF12, Colour::kInk, 0, 0, 0);
    fitLabel(sub, 118, 57, 110, LV_TEXT_ALIGN_RIGHT);
    // Two-line list rows make the name and current value readable independently.
    lv_obj_t *settings = makePanel(control_page_, 8, 80, 224, 192, 15, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    const char *rowNames[3] = {"BRIGHTNESS", "AUTO-DIM", "MAP ORIENTATION"};
    for (int i = 0; i < 3; ++i)
    {
        lv_obj_t *row = makeBare(settings);
        lv_obj_set_pos(row, 10, 10 + i * 59);
        lv_obj_set_size(row, 204, 52);
        lv_obj_set_style_radius(row, 12, 0);
        lv_obj_set_style_bg_color(row, lvHex(Colour::kInk), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_color(row, lvHex(Colour::kInk), 0);
        lv_obj_set_style_border_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(row, 1, 0);
        control_rows_[i] = row;

        control_indicators_[i] = makePanel(row, 8, 8, 4, 34, 2, Colour::kPaper, Colour::kPaper, 0, 0);

        lv_obj_t *label = makeLabel(row, rowNames[i], kF14, Colour::kInk, 1, 22, 6);
        fitLabel(label, 22, 6, 170, LV_TEXT_ALIGN_LEFT);
        control_labels_[i] = label;

        lv_obj_t *val = makeLabel(row, "", kF20, Colour::kInk, 0, 22, 25);
        fitLabel(val, 22, 25, 170, LV_TEXT_ALIGN_LEFT);
        control_value_objs_[i] = val;
        control_values_[i] = bindLabel(val, kF20, Colour::kInk, "");
    }
    selected_row_ = 0;
    applied_row_ = -1;
    applyRowStyles();

    // The selected row becomes a compact editor; saving restores the list.
    edit_panel_ = makePanel(control_page_, 8, 80, 224, 192, 15, Colour::kInk, Colour::kInk, Colour::kInk, 0);
    lv_obj_t *editName = makeLabel(edit_panel_, "BRIGHTNESS", kF16, Colour::kPaper, 1, 15, 20);
    fitLabel(editName, 15, 20, 194, LV_TEXT_ALIGN_LEFT);
    edit_label_ = bindLabel(editName, kF16, Colour::kPaper, "BRIGHTNESS");
    lv_obj_t *editValue = makeLabel(edit_panel_, "100%", kF40, Colour::kPaper, 0, 0, 84);
    fitLabel(editValue, 12, 84, 200, LV_TEXT_ALIGN_CENTER);
    edit_value_ = bindLabel(editValue, kF40, Colour::kPaper, "100%");
    lv_obj_t *editHint = makeLabel(edit_panel_, "LEFT  -     RIGHT  +", kF12, Colour::kPaper, 1, 0, 155);
    fitLabel(editHint, 0, 155, 224, LV_TEXT_ALIGN_CENTER);
    lv_obj_add_flag(edit_panel_, LV_OBJ_FLAG_HIDDEN);
    edit_panel_visible_ = false;
    control_list_visible_ = true;
    for (int i = 0; i < 3; ++i)
        lv_obj_set_style_pad_all(control_rows_[i], 0, 0);
}

void LvglUi::Impl::buildSplash()
{
    splash_layer_ = makeBare(screen_);
    lv_obj_set_pos(splash_layer_, 0, 0);
    lv_obj_set_size(splash_layer_, kScreenW, kScreenH);

    splash_canvas_ = lv_canvas_create(splash_layer_);
    lv_obj_t *canvas = splash_canvas_;
    lv_obj_remove_style_all(canvas);
    clearInteractionFlags(canvas);
    lv_obj_set_pos(canvas, (kScreenW - kSplashArtW) / 2, 8);
    lv_canvas_set_buffer(canvas, splash_mem_, kSplashArtW, kSplashArtH, LV_IMG_CF_TRUE_COLOR);
    renderSplashArt(static_cast<uint16_t *>(splash_mem_), kSplashArtW, kSplashArtH);
    lv_obj_invalidate(canvas);

    lv_obj_t *title = makeLabel(splash_layer_, "CYCLOMETER", kF24, Colour::kInk, 1, 0, 117);
    fitLabel(title, 0, 117, kScreenW, LV_TEXT_ALIGN_CENTER);
    lv_obj_t *sub = makeLabel(splash_layer_, "RIDE WITH CLARITY", kF12, Colour::kInk, 1, 0, 151);
    fitLabel(sub, 0, 151, kScreenW, LV_TEXT_ALIGN_CENTER);
    lv_obj_t *track = makePanel(splash_layer_, (kScreenW - kSplashBarW) / 2, 185, kSplashBarW, 4, 2,
                                Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    splash_bar_w_ = -1;
    // Fill lives in the 2 px content interior of the outlined 4 px track.
    splash_bar_fill_ = makePanel(track, 0, 0, 1, 2, 1, Colour::kInk, Colour::kInk, 0, 0);
    lv_obj_add_flag(splash_bar_fill_, LV_OBJ_FLAG_HIDDEN);
}

void LvglUi::Impl::buildFooter()
{
    lv_obj_t *footer = makePanel(screen_, 0, kFooterY, kScreenW, kScreenH - kFooterY, 0, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    footer_left_ = makePanel(footer, 8, 14, 72, 28, 8, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    footer_right_ = makePanel(footer, 160, 14, 72, 28, 8, Colour::kPaper, Colour::kPaper, Colour::kInk, 1);
    footer_ok_ = makePanel(footer, 84, 6, 72, 34, 9, Colour::kInk, Colour::kInk, Colour::kInk, 0);
    lv_obj_t *leftText = makeLabel(footer_left_, "", kF12, Colour::kInk, 0, 0, 7);
    lv_obj_t *rightText = makeLabel(footer_right_, "", kF12, Colour::kInk, 0, 0, 7);
    lv_obj_t *okText = makeLabel(footer_ok_, "", kF12, Colour::kPaper, 0, 0, 8);
    footer_left_text_ = bindLabel(leftText, kF12, Colour::kInk, "");
    footer_right_text_ = bindLabel(rightText, kF12, Colour::kInk, "");
    footer_ok_text_ = bindLabel(okText, kF12, Colour::kPaper, "");
    for (lv_obj_t *label : {leftText, rightText, okText})
        fitLabel(label, 0, 0, 72, LV_TEXT_ALIGN_CENTER);
}

void LvglUi::Impl::buildUi()
{
    buildTopbar();
    buildRide();
    buildRoute();
    buildControl();
    buildFooter();
    buildSplash();

    lv_obj_add_flag(topbar_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ride_page_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(route_page_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(control_page_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(lv_obj_get_parent(footer_left_), LV_OBJ_FLAG_HIDDEN);
    page_ = Page::Ride;
    setNavigationMode(static_cast<int>(NavMode::Browse));
}

// -----------------------------------------------------------------------------
// Lifecycle and LVGL driver plumbing
// -----------------------------------------------------------------------------
bool LvglUi::Impl::initialize(Platform &platform, uint16_t width, uint16_t height)
{
    if (disp_)
        shutdown();
    if (width != kScreenW || height != kScreenH)
        return false;

    platform_ = &platform;
    width_ = width;
    height_ = height;

    // lv_init() is idempotent; we never call lv_deinit() so a shared LVGL core
    // (if another display already uses it) keeps its global state intact.
    lv_init();

    draw_mem_ = platform_->allocateBuffer(static_cast<size_t>(kDrawBufPixels) * sizeof(uint16_t));
    if (!draw_mem_)
    {
        shutdown();
        return false;
    }
    map_mem_ = platform_->allocateBuffer(static_cast<size_t>(kMaxMapW) * static_cast<size_t>(kMaxMapH) * sizeof(uint16_t));
    if (!map_mem_)
    {
        shutdown();
        return false;
    }
    splash_mem_ = platform_->allocateBuffer(static_cast<size_t>(kSplashArtW) * static_cast<size_t>(kSplashArtH) * sizeof(uint16_t));
    if (!splash_mem_)
    {
        shutdown();
        return false;
    }

    std::memset(&draw_buf_, 0, sizeof(draw_buf_));
    std::memset(&disp_drv_, 0, sizeof(disp_drv_));
    lv_disp_draw_buf_init(&draw_buf_, draw_mem_, nullptr, kDrawBufPixels);
    lv_disp_drv_init(&disp_drv_);
    disp_drv_.hor_res = width_;
    disp_drv_.ver_res = height_;
    disp_drv_.draw_buf = &draw_buf_;
    disp_drv_.flush_cb = &Impl::flushCb;
    disp_drv_.user_data = this;

    disp_ = lv_disp_drv_register(&disp_drv_);
    if (!disp_)
    {
        shutdown();
        return false;
    }
    screen_ = lv_disp_get_scr_act(disp_);
    if (!screen_)
    {
        shutdown();
        return false;
    }

    lv_obj_remove_style_all(screen_);
    lv_obj_clear_flag(screen_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(screen_, lvHex(Colour::kPaper), 0);
    lv_obj_set_style_bg_opa(screen_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(screen_, 0, 0);
    lv_obj_set_style_pad_all(screen_, 0, 0);
    lv_obj_set_scrollbar_mode(screen_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_size(screen_, width_, height_);

    page_ = Page::Ride;
    nav_mode_ = NavMode::Browse;
    editing_ = false;
    selected_row_ = 0;
    applied_row_ = -1;
    applied_settings_ = Settings{};
    preview_settings_ = Settings{};
    splash_active_ = true;
    has_prev_model_ = false;
    has_prev_layout_ = false;
    map_force_dirty_ = true;
    map_data_dirty_ = false;
    map_ever_drawn_ = false;
    last_overlay_valid_ = false;
    last_overlay_heading_up_ = false;
    prev_track_.clear();
    last_tick_ = std::chrono::steady_clock::now();
    splash_start_ = last_tick_;
    has_tick_ = true;
    gps_inverted_state_ = -1;
    ride_status_inverted_state_ = -1;
    route_status_inverted_state_ = -1;
    time_paused_state_ = -1;
    applied_row_ = -1;
    neutral_lut_ = makeNeutralGrayLut();

    buildUi();
    return true;
}

void LvglUi::Impl::shutdown()
{
    if (disp_)
    {
        // lv_disp_remove deletes all screens/widgets belonging to our display and
        // its refr timer.  It does not touch other displays or the LVGL core.
        lv_disp_t *d = disp_;
        disp_ = nullptr;
        screen_ = nullptr;
        lv_disp_remove(d);
    }
    topbar_ = nullptr;
    for (int i = 0; i < 3; ++i)
    {
        page_dots_[i] = nullptr;
        control_rows_[i] = nullptr;
        control_indicators_[i] = nullptr;
        control_labels_[i] = nullptr;
        control_value_objs_[i] = nullptr;
    }
    gps_box_ = nullptr;
    gps_dot_ = nullptr;
    ride_page_ = nullptr;
    route_page_ = nullptr;
    control_page_ = nullptr;
    splash_layer_ = nullptr;
    splash_bar_fill_ = nullptr;
    splash_canvas_ = nullptr;
    edit_panel_ = nullptr;
    edit_label_.obj = nullptr;
    edit_value_.obj = nullptr;
    ride_pause_btn_ = nullptr;
    ride_pause_label_.obj = nullptr;
    ride_reset_btn_ = nullptr;
    ride_reset_label_.obj = nullptr;
    ride_pause_visible_ = true;
    ride_reset_visible_ = true;
    control_list_visible_ = true;
    edit_panel_visible_ = false;
    footer_left_ = nullptr;
    footer_right_ = nullptr;
    footer_ok_ = nullptr;
    footer_left_text_.obj = nullptr;
    footer_right_text_.obj = nullptr;
    footer_ok_text_.obj = nullptr;
    speed_dot_ = nullptr;
    speed_bar_fill_ = nullptr;
    time_card_ = nullptr;
    time_dot_ = nullptr;
    ride_card_ = nullptr;
    ride_clip_ = nullptr;
    ride_hint_ = nullptr;
    route_card_ = nullptr;
    route_clip_ = nullptr;
    route_hint_ = nullptr;
    map_canvas_ = nullptr;
    gps_label_.obj = nullptr;
    clock_label_.obj = nullptr;
    speed_value_.obj = nullptr;
    dist_value_.obj = nullptr;
    time_value_.obj = nullptr;
    time_title_.obj = nullptr;
    alt_value_.obj = nullptr;
    ride_status_pill_.box = nullptr;
    ride_status_pill_.label.obj = nullptr;
    route_status_pill_.box = nullptr;
    route_status_pill_.label.obj = nullptr;
    route_heading_.obj = nullptr;
    route_altitude_.obj = nullptr;
    route_trip_.obj = nullptr;
    for (int i = 0; i < 3; ++i)
        control_values_[i].obj = nullptr;

    if (platform_)
    {
        if (splash_mem_)
        {
            platform_->freeBuffer(splash_mem_);
            splash_mem_ = nullptr;
        }
        if (map_mem_)
        {
            platform_->freeBuffer(map_mem_);
            map_mem_ = nullptr;
        }
        if (draw_mem_)
        {
            platform_->freeBuffer(draw_mem_);
            draw_mem_ = nullptr;
        }
    }
    platform_ = nullptr;
    splash_active_ = false;
    has_prev_model_ = false;
    has_tick_ = false;
    nav_mode_ = NavMode::Browse;
    editing_ = false;
    splash_bar_w_ = -1;
    speed_bar_w_ = -1;
    map_active_w_ = 0;
    map_active_h_ = 0;
    splash_start_ = {};
    last_map_draw_ = {};
    last_overlay_valid_ = false;
    last_overlay_heading_up_ = false;
}

void LvglUi::Impl::flushCb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_p)
{
    Impl *self = drv ? static_cast<Impl *>(drv->user_data) : nullptr;
    if (self && self->platform_ && area && color_p)
        self->presentArea(area, color_p);
    // Ready must be signalled even if present() returned false or was skipped.
    lv_disp_flush_ready(drv);
}

void LvglUi::Impl::presentArea(const lv_area_t *area, lv_color_t *color_p)
{
    // LVGL 8 hands us a tightly packed, native RGB565 rectangle.  Clamp it to
    // the registered display area before forwarding the half-open Rect.
    const int32_t ax1 = area->x1;
    const int32_t ay1 = area->y1;
    const int32_t ax2 = area->x2 + 1;
    const int32_t ay2 = area->y2 + 1;
    const int32_t x1 = std::max<int32_t>(0, ax1);
    const int32_t y1 = std::max<int32_t>(0, ay1);
    const int32_t x2 = std::min<int32_t>(width_, ax2);
    const int32_t y2 = std::min<int32_t>(height_, ay2);
    if (x1 >= x2 || y1 >= y2)
        return;
    Rect r;
    r.x1 = static_cast<uint16_t>(x1);
    r.y1 = static_cast<uint16_t>(y1);
    r.x2 = static_cast<uint16_t>(x2);
    r.y2 = static_cast<uint16_t>(y2);
    uint16_t *pixels = reinterpret_cast<uint16_t *>(color_p);
    if (x1 != ax1 || y1 != ay1 || x2 != ax2 || y2 != ay2)
    {
        // LVGL only supplies in-bounds flush areas for the registered 240x320
        // resolution; keep this guard so a malformed/out-of-range area can
        // never leak past the clamped Rect into Platform::present().
        return;
    }
    // The UI palette is strictly ink + paper.  LVGL's antialiased text/rounded
    // edges blend those in RGB565, where green has an extra bit and the naive
    // expansion can look slightly tinted.  Snap every pixel to the nearest
    // exact-neutral RGB565 gray (R == G == B after 8-bit expansion) before the
    // frame reaches the platform; pure ink/paper pixels are unchanged.
    const size_t pixelCount = static_cast<size_t>(x2 - x1) * static_cast<size_t>(y2 - y1);
    for (size_t i = 0; i < pixelCount; ++i)
        pixels[i] = neutral_lut_[luma565(pixels[i])];
    (void)platform_->present(r, pixels);
}

void LvglUi::Impl::advanceTick()
{
    const auto now = std::chrono::steady_clock::now();
    if (!has_tick_)
    {
        last_tick_ = now;
        has_tick_ = true;
        return;
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_tick_).count();
    if (ms <= 0)
        return;
    if (ms > 0x7FFFFFFFLL)
    {
        lv_tick_inc(0x7FFFFFFFu);
        last_tick_ = now;
        return;
    }
    lv_tick_inc(static_cast<uint32_t>(ms));
    last_tick_ += std::chrono::milliseconds(ms);
}

void LvglUi::Impl::renderNow()
{
    if (!disp_)
        return;
    lv_timer_handler();
    lv_refr_now(disp_);
}

// -----------------------------------------------------------------------------
// Splash, page switching and small immediate helpers
// -----------------------------------------------------------------------------
void LvglUi::Impl::updateSplashProgress(std::chrono::steady_clock::time_point now)
{
    if (!splash_active_)
        return;
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - splash_start_).count();
    if (elapsed >= kSplashMs)
    {
        finishSplash();
        return;
    }
    float t = elapsed > 0 ? static_cast<float>(elapsed) / static_cast<float>(kSplashMs) : 0.0f;
    t = std::max(0.0f, std::min(1.0f, t));
    const int w = std::max(0, std::min(kSplashBarInnerW, static_cast<int>(std::lround(t * kSplashBarInnerW))));
    if (w == splash_bar_w_)
        return;
    splash_bar_w_ = w;
    if (!splash_bar_fill_)
        return;
    if (w <= 0)
    {
        lv_obj_add_flag(splash_bar_fill_, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_clear_flag(splash_bar_fill_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_width(splash_bar_fill_, w);
    }
}

void LvglUi::Impl::finishSplash()
{
    if (!splash_active_)
        return;
    splash_active_ = false;
    if (splash_layer_)
    {
        lv_obj_del(splash_layer_);
        splash_layer_ = nullptr;
    }
    splash_bar_fill_ = nullptr;
    splash_canvas_ = nullptr;
    if (splash_mem_ && platform_)
    {
        platform_->freeBuffer(splash_mem_);
        splash_mem_ = nullptr;
    }
    if (topbar_)
        lv_obj_clear_flag(topbar_, LV_OBJ_FLAG_HIDDEN);
    if (footer_left_)
        lv_obj_clear_flag(lv_obj_get_parent(footer_left_), LV_OBJ_FLAG_HIDDEN);
    nav_mode_ = NavMode::Browse;
    editing_ = false;
    showPage(page_);
}

void LvglUi::Impl::showPage(Page target)
{
    if (!ride_page_ || !route_page_ || !control_page_)
        return;
    page_ = target;
    if (splash_active_)
        return;
    if (target == Page::Ride)
        lv_obj_clear_flag(ride_page_, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(ride_page_, LV_OBJ_FLAG_HIDDEN);
    if (target == Page::Route)
        lv_obj_clear_flag(route_page_, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(route_page_, LV_OBJ_FLAG_HIDDEN);
    if (target == Page::Control)
        lv_obj_clear_flag(control_page_, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(control_page_, LV_OBJ_FLAG_HIDDEN);
    setNavigationMode(static_cast<int>(NavMode::Browse));
    updatePageIndicators();
    if (target == Page::Route)
        prepareMapForPage(target);
    lv_obj_move_foreground(lv_obj_get_parent(footer_left_));
}

void LvglUi::Impl::updatePageIndicators()
{
    if (!topbar_)
        return;
    for (int i = 0; i < 3; ++i)
    {
        if (!page_dots_[i])
            continue;
        const bool active = static_cast<int>(page_) == i;
        const int w = active ? 14 : 4;
        lv_obj_set_width(page_dots_[i], w);
        // Active page: solid ink bar.  Inactive: white-centred ink ring.
        lv_obj_set_style_bg_color(page_dots_[i], lvHex(active ? Colour::kInk : Colour::kPaper), 0);
        lv_obj_set_style_bg_opa(page_dots_[i], LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(page_dots_[i], active ? 0 : 1, 0);
        lv_obj_set_style_border_color(page_dots_[i], lvHex(Colour::kInk), 0);
        lv_obj_set_style_border_opa(page_dots_[i], LV_OPA_COVER, 0);
        lv_obj_set_pos(page_dots_[i], 10 + i * 18 + (active ? 0 : 5), 37);
    }
}

void LvglUi::Impl::applyRowStyles()
{
    for (int i = 0; i < 3; ++i)
    {
        lv_obj_t *row = control_rows_[i];
        if (!row)
            continue;
        const bool sel = i == selected_row_;
        // Border marks the focused row without inverting the whole card.
        // While editing, the editor covers the list instead of implying focus.
        lv_obj_set_style_bg_color(row, lvHex(sel ? Colour::kInk : Colour::kPaper), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(row, sel ? 2 : 1, 0);
        if (sel)
            lv_obj_clear_flag(control_indicators_[i], LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(control_indicators_[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_text_color(control_labels_[i], lvHex(Colour::kInk), 0);
        setDynColour(control_values_[i], Colour::kInk);
    }
    applied_row_ = selected_row_;
}

void LvglUi::Impl::applyEditStyles()
{
    if (!disp_ || !edit_panel_ || !control_rows_[0] || !control_rows_[0]->parent)
        return;
    setObjVisible(lv_obj_get_parent(control_rows_[0]), !editing_, control_list_visible_);
    setObjVisible(edit_panel_, editing_, edit_panel_visible_);
}

void LvglUi::Impl::setNavigationMode(const int mode)
{
    nav_mode_ = static_cast<NavMode>(mode);
    editing_ = nav_mode_ == NavMode::Edit;
    applyEditStyles();
    updateFooter();
}

void LvglUi::Impl::updateFooter()
{
    // Keep controls self-describing: content changes silently update hints
    // without refreshing anything outside this frame's footer strip.
    if (!footer_left_ || splash_active_)
        return;
    const ControlRow row = static_cast<ControlRow>(std::clamp(selected_row_, 0, 2));
    const char *left = "BACK";
    const char *right = "NEXT";
    const char *ok = "OK";
    if (nav_mode_ == NavMode::ResetConfirm)
    {
        left = "CANCEL";
        right = "";
        ok = "RESET";
    }
    else if (page_ == Page::Ride && !editing_)
    {
        left = "CONTROL";
        right = "ROUTE";
        ok = "TIMER";
    }
    else if (page_ == Page::Route)
    {
        left = "RIDE";
        right = "CONTROL";
        ok = "DIRECTION";
    }
    else if (page_ == Page::Control && !editing_)
    {
        left = "ROUTE";
        right = "RIDE";
        ok = "EDIT";
    }
    else if (page_ == Page::Control && editing_)
    {
        const bool toggle = row != ControlRow::Brightness;
        left = toggle ? "TOGGLE" : "LESS";
        right = toggle ? "TOGGLE" : "MORE";
        ok = "SAVE";
    }
    setDynText(footer_left_text_, left);
    setDynText(footer_right_text_, right);
    setDynText(footer_ok_text_, ok);
    if (right[0] == '\0')
        lv_obj_add_flag(footer_right_, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_clear_flag(footer_right_, LV_OBJ_FLAG_HIDDEN);
}

void LvglUi::Impl::selectRow(const int delta)
{
    const int next = (std::clamp(selected_row_, 0, 2) + delta + 3) % 3;
    if (selected_row_ == next)
        return;
    selected_row_ = next;
    applyRowStyles();
    updateFooter();
}

void LvglUi::Impl::beginEdit()
{
    const ControlRow row = static_cast<ControlRow>(std::clamp(selected_row_, 0, 2));
    if (row == ControlRow::AutoDim || row == ControlRow::Orientation)
    {
        setNavigationMode(static_cast<int>(NavMode::Edit));
        return;
    }
    setNavigationMode(static_cast<int>(NavMode::Edit));
}

void LvglUi::Impl::adjustValue(const int delta)
{
    if (selected_row_ == static_cast<int>(ControlRow::Brightness))
    {
        int index = 0;
        for (size_t i = 0; i < kBrightnessLevels.size(); ++i)
        {
            if (kBrightnessLevels[i] == preview_settings_.brightness_percent)
                index = static_cast<int>(i);
        }
        index = std::clamp(index + delta, 0, static_cast<int>(kBrightnessLevels.size()) - 1);
        preview_settings_.brightness_percent = kBrightnessLevels[static_cast<size_t>(index)];
    }
    else if (selected_row_ == static_cast<int>(ControlRow::AutoDim))
    {
        preview_settings_.auto_dim = !preview_settings_.auto_dim;
    }
    else
    {
        preview_settings_.orientation = preview_settings_.orientation == OrientationMode::HeadingUp
            ? OrientationMode::NorthUp : OrientationMode::HeadingUp;
    }
}

void LvglUi::Impl::finishEdit(const bool commit)
{
    if (!editing_)
        return;
    if (!commit)
        preview_settings_ = applied_settings_;
    setNavigationMode(static_cast<int>(NavMode::Browse));
}

std::optional<Command> LvglUi::Impl::commitCommand()
{
    const ControlRow row = static_cast<ControlRow>(std::clamp(selected_row_, 0, 2));
    const bool autoDimChanged = preview_settings_.auto_dim != applied_settings_.auto_dim;
    Command cmd;
    if (row == ControlRow::Brightness
        && preview_settings_.brightness_percent != applied_settings_.brightness_percent)
    {
        cmd.type = CommandType::SetBrightness;
        cmd.brightness_percent = preview_settings_.brightness_percent;
        return cmd;
    }
    if (row == ControlRow::AutoDim && autoDimChanged)
    {
        cmd.type = CommandType::ToggleAutoDim;
        return cmd;
    }
    if (row == ControlRow::Orientation
        && preview_settings_.orientation != applied_settings_.orientation)
    {
        cmd.type = CommandType::ToggleOrientation;
        return cmd;
    }
    return std::nullopt;
}

std::optional<Command> LvglUi::Impl::cycleOrientation(const int delta)
{
    if (delta == 0)
        return std::nullopt;
    Command cmd;
    cmd.type = CommandType::ToggleOrientation;
    return cmd;
}

Ui::Model LvglUi::Impl::buildRenderModel(const Ui::Model &model) const
{
    Ui::Model m = model;
    if (editing_)
        m.settings = preview_settings_;
    return m;
}

void LvglUi::Impl::updateCommandButtons(const Model &model, const Capabilities &)
{
    if (!ride_pause_btn_ || !ride_reset_btn_)
        return;
    const bool confirm = nav_mode_ == NavMode::ResetConfirm;
    setObjVisible(ride_pause_btn_, true, ride_pause_visible_);
    setObjVisible(ride_reset_btn_, true, ride_reset_visible_);
    const bool dimmed = confirm || model.timer_paused;
    const char *pauseText = confirm ? "ESC" : (model.timer_paused ? ">" : "||");
    const char *resetText = confirm ? "OK" : "0";
    setDynText(ride_pause_label_, pauseText);
    setDynText(ride_reset_label_, resetText);
    applyInvertedBox(ride_pause_btn_, model.timer_paused && !confirm);
    applyInvertedBox(ride_reset_btn_, confirm);
    setDynColour(ride_pause_label_, model.timer_paused && !confirm ? Colour::kPaper : Colour::kInk);
    setDynColour(ride_reset_label_, confirm ? Colour::kPaper : Colour::kInk);
    setDynText(time_title_, confirm ? "RESET?" : (model.timer_paused ? "PAUSED" : "TIME"));
    setDynColour(time_title_, dimmed ? Colour::kPaper : Colour::kInk);
    setDynColour(time_value_, dimmed ? Colour::kPaper : Colour::kInk);
    setObjVisible(time_dot_, model.timer_paused && !confirm, time_dot_visible_);
    applyInvertedBox(time_card_, dimmed);
}

void LvglUi::Impl::prepareMapForPage(Page target)
{
    if (!map_canvas_ || !map_mem_)
        return;
    int w = 0;
    int h = 0;
    lv_obj_t *clip = nullptr;
    if (target == Page::Ride)
    {
        w = kRideMapW;
        h = kRideMapH;
        clip = ride_clip_;
    }
    else if (target == Page::Route)
    {
        w = kRouteMapW;
        h = kRouteMapH;
        clip = route_clip_;
    }
    else
    {
        return;
    }
    if (!clip)
        return;
    // The single PSRAM canvas buffer is reused: one canvas widget is moved into
    // the active page's rounded clip container and re-described with its size.
    lv_obj_set_parent(map_canvas_, clip);
    lv_obj_set_pos(map_canvas_, 0, 0);
    lv_canvas_set_buffer(map_canvas_, map_mem_, w, h, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(map_canvas_, 0, 0);
    map_active_w_ = w;
    map_active_h_ = h;
    map_force_dirty_ = true;
}

void LvglUi::Impl::setSpeedBarWidth(int w)
{
    w = std::max(0, std::min(kSpeedBarInnerW, w));
    if (w == speed_bar_w_)
        return;
    speed_bar_w_ = w;
    if (!speed_bar_fill_)
        return;
    if (w <= 0)
    {
        lv_obj_add_flag(speed_bar_fill_, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_clear_flag(speed_bar_fill_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_width(speed_bar_fill_, w);
    }
}

void LvglUi::Impl::setHintVisible(lv_obj_t *hint, bool visible, bool &state)
{
    if (hint)
        setObjVisible(hint, visible, state);
}

// -----------------------------------------------------------------------------
// Model -> widgets
// -----------------------------------------------------------------------------
void LvglUi::Impl::updateTopbar(const Model &model, const Capabilities &caps)
{
    const char *gpsText = "GPS --";
    bool gpsInverted = false;
    gpsAppearance(model, caps, gpsText, gpsInverted);
    const uint32_t gpsColour = gpsInverted ? Colour::kPaper : Colour::kInk;
    setDynText(gps_label_, gpsText);
    setDynColour(gps_label_, gpsColour);
    if (gps_dot_colour_ != gpsColour)
    {
        gps_dot_colour_ = gpsColour;
        lv_obj_set_style_bg_color(gps_dot_, lvHex(gpsColour), 0);
    }
    // No fix: ink capsule with paper text/dot (state by shape + wording).
    if (gps_inverted_state_ != (gpsInverted ? 1 : 0))
    {
        gps_inverted_state_ = gpsInverted ? 1 : 0;
        applyInvertedBox(gps_box_, gpsInverted);
    }

    char buf[16];
    if (caps.clock)
    {
        const int hh = std::min<int>(model.hour, 23);
        const int mm = std::min<int>(model.minute, 59);
        std::snprintf(buf, sizeof(buf), "%02d:%02d", hh, mm);
    }
    else
    {
        std::snprintf(buf, sizeof(buf), "--:--");
    }
    setDynText(clock_label_, buf);
}

void LvglUi::Impl::updateRide(const Model &model, const Capabilities &caps)
{
    char buf[48];
    updateCommandButtons(model, caps);

    // ---- SPEED ----
    if (caps.speed)
    {
        const float sp = std::min(std::max(model.speed_kph, 0.0f), 9999.0f);
        const int tenths = static_cast<int>(std::lround(sp * 10.0f));
        if (tenths < 1000)
        {
            setDynFont(speed_value_, kF40);
            std::snprintf(buf, sizeof(buf), "%d.%d", tenths / 10, tenths % 10);
        }
        else
        {
            setDynFont(speed_value_, kF24);
            std::snprintf(buf, sizeof(buf), "%d", static_cast<int>(std::lround(sp)));
        }
        setDynText(speed_value_, buf);
        setDynColour(speed_value_, Colour::kPaper);
    }
    else
    {
        setDynFont(speed_value_, kF40);
        setDynText(speed_value_, "--");
        setDynColour(speed_value_, Colour::kPaper);
    }
    const float frac = caps.speed ? std::max(0.0f, std::min(1.0f, model.speed_kph / 60.0f)) : 0.0f;
    setSpeedBarWidth(static_cast<int>(std::lround(frac * kSpeedBarInnerW)));

    // ---- DISTANCE ----
    if (caps.ride)
    {
        const double km = std::min(model.trip_km, 99999.0);
        // Size classes keep the number plus its right-aligned "km" unit apart
        // even at the largest values of each class.
        if (km < 10.0)
        {
            setDynFont(dist_value_, kF24);
            std::snprintf(buf, sizeof(buf), "%.2f", km);
        }
        else if (km < 100.0)
        {
            setDynFont(dist_value_, kF20);
            std::snprintf(buf, sizeof(buf), "%.2f", km);
        }
        else if (km < 1000.0)
        {
            setDynFont(dist_value_, kF20);
            std::snprintf(buf, sizeof(buf), "%.1f", km);
        }
        else
        {
            setDynFont(dist_value_, kF18);
            std::snprintf(buf, sizeof(buf), "%.0f", km);
        }
        setDynText(dist_value_, buf);
        setDynColour(dist_value_, Colour::kInk);
    }
    else
    {
        setDynFont(dist_value_, kF24);
        setDynText(dist_value_, "--");
        setDynColour(dist_value_, Colour::kInk);
    }

    // ---- TIME ----
    const int paused = model.timer_paused ? 1 : 0;
    {
        const uint32_t sec = model.elapsed_seconds;
        if (sec < 3600u)
        {
            setDynFont(time_value_, kF24);
            std::snprintf(buf, sizeof(buf), "%02u:%02u", static_cast<unsigned>(sec / 60u),
                          static_cast<unsigned>(sec % 60u));
        }
        else
        {
            uint32_t hours = sec / 3600u;
            if (hours > 999u)
                hours = 999u;
            if (hours < 10u)
                setDynFont(time_value_, kF20);
            else if (hours < 100u)
                setDynFont(time_value_, kF18);
            else
                setDynFont(time_value_, kF16);
            std::snprintf(buf, sizeof(buf), "%u:%02u:%02u", static_cast<unsigned>(hours),
                          static_cast<unsigned>((sec / 60u) % 60u), static_cast<unsigned>(sec % 60u));
        }
        setDynText(time_value_, buf);
        const bool dimmed = paused || nav_mode_ == NavMode::ResetConfirm;
        setDynColour(time_value_, dimmed ? Colour::kPaper : Colour::kInk);
    }

    // ---- ALTITUDE ----
    if (caps.altitude)
    {
        const double a = std::max(-999999.0, std::min(999999.0, static_cast<double>(model.altitude_m)));
        const int av = static_cast<int>(std::llround(a));
        const int absAv = av < 0 ? -av : av;
        if (absAv < 1000)
            setDynFont(alt_value_, kF24);
        else if (absAv < 10000)
            setDynFont(alt_value_, kF20);
        else
            setDynFont(alt_value_, kF18);
        std::snprintf(buf, sizeof(buf), "%d", av);
        setDynText(alt_value_, buf);
        setDynColour(alt_value_, Colour::kInk);
    }
    else
    {
        setDynFont(alt_value_, kF24);
        setDynText(alt_value_, "--");
        setDynColour(alt_value_, Colour::kInk);
    }

    // ---- Map pill and empty-position hint ----
    bool statusInverted = false;
    mapStatusAppearance(model, caps, buf, sizeof(buf), statusInverted);
    setDynText(ride_status_pill_.label, buf);
    setDynColour(ride_status_pill_.label, statusInverted ? Colour::kPaper : Colour::kInk);
    if (ride_status_inverted_state_ != (statusInverted ? 1 : 0))
    {
        ride_status_inverted_state_ = statusInverted ? 1 : 0;
        applyInvertedBox(ride_status_pill_.box, statusInverted);
    }
    const bool hint = !caps.fix || !model.position_valid;
    setHintVisible(ride_hint_, hint, ride_hint_visible_);
}

void LvglUi::Impl::updateRoute(const Model &model, const Capabilities &caps)
{
    char buf[48];
    bool statusInverted = false;
    mapStatusAppearance(model, caps, buf, sizeof(buf), statusInverted);
    setDynText(route_status_pill_.label, buf);
    setDynColour(route_status_pill_.label, statusInverted ? Colour::kPaper : Colour::kInk);
    if (route_status_inverted_state_ != (statusInverted ? 1 : 0))
    {
        route_status_inverted_state_ = statusInverted ? 1 : 0;
        applyInvertedBox(route_status_pill_.box, statusInverted);
    }
    setHintVisible(route_hint_, !caps.fix || !model.position_valid, route_hint_visible_);

    if (caps.heading)
    {
        std::snprintf(buf, sizeof(buf), "%03d\xC2\xB0", headingDegrees(model.heading_deg));
        setDynText(route_heading_, buf);
        setDynColour(route_heading_, Colour::kInk);
    }
    else if (caps.heading)
    {
        std::snprintf(buf, sizeof(buf), "%03d", headingDegrees(model.heading_deg));
        setDynText(route_heading_, buf);
        setDynColour(route_heading_, Colour::kInk);
    }
    else
    {
        setDynText(route_heading_, "--");
        setDynColour(route_heading_, Colour::kInk);
    }

    if (caps.altitude)
    {
        const double a = std::max(-999999.0, std::min(999999.0, static_cast<double>(model.altitude_m)));
        std::snprintf(buf, sizeof(buf), "%d m", static_cast<int>(std::llround(a)));
        setDynText(route_altitude_, buf);
        setDynColour(route_altitude_, Colour::kInk);
    }
    else
    {
        setDynText(route_altitude_, "--");
        setDynColour(route_altitude_, Colour::kInk);
    }

    if (caps.ride)
    {
        const double km = std::min(model.trip_km, 99999.0);
        if (km < 100.0)
            std::snprintf(buf, sizeof(buf), "%.1f km", km);
        else
            std::snprintf(buf, sizeof(buf), "%.0f km", std::min(km, 9999.0));
        setDynText(route_trip_, buf);
        setDynColour(route_trip_, Colour::kInk);
    }
    else
    {
        setDynText(route_trip_, "--");
        setDynColour(route_trip_, Colour::kInk);
    }
}

void LvglUi::Impl::updateControl(const Model &model)
{
    if (applied_row_ != selected_row_)
        applyRowStyles();
    char buf[24];
    const Settings &settings = editing_ ? preview_settings_ : model.settings;
    int brightness = static_cast<int>(settings.brightness_percent);
    brightness = std::max(0, std::min(100, brightness));
    std::snprintf(buf, sizeof(buf), "%d%%", brightness);
    setDynText(control_values_[0], buf);
    setDynText(control_values_[1], settings.auto_dim ? "ON" : "OFF");
    setDynText(control_values_[2], settings.orientation == OrientationMode::HeadingUp ? "HEADING UP" : "NORTH UP");
    if (editing_)
    {
        static constexpr const char *kNames[3] = {"BRIGHTNESS", "AUTO-DIM", "MAP ORIENTATION"};
        setDynText(edit_label_, kNames[selected_row_]);
        setDynFont(edit_value_, selected_row_ == 2 ? kF24 : kF40);
        setDynText(edit_value_, selected_row_ == 0 ? buf : (selected_row_ == 1 ? (settings.auto_dim ? "ON" : "OFF")
            : (settings.orientation == OrientationMode::HeadingUp ? "HEADING UP" : "NORTH UP")));
    }
}

// -----------------------------------------------------------------------------
// Map change detection (throttled heading rotation; immediate structural changes)
// -----------------------------------------------------------------------------
void LvglUi::Impl::detectMapChanges(const Model &model)
{
    const Capabilities caps = capabilitiesOf(model);
    // Match what was actually rendered by the last map draw: a usable overlay's
    // returned orientation wins, otherwise the local request condition applies.
    const bool effectiveHeadingUp = last_overlay_valid_
                                        ? (last_overlay_heading_up_ && caps.heading)
                                        : headingUpEnabled(model, caps);
    if (!has_prev_model_)
    {
        map_force_dirty_ = true;
    }
    else
    {
        if (model.settings.orientation != prev_orientation_)
            map_force_dirty_ = true;
        if (model.position_valid != prev_position_valid_ || model.gnss_valid != prev_gnss_valid_ ||
            model.fix != prev_fix_)
            map_force_dirty_ = true;
        if (model.heading_valid != prev_heading_valid_)
            map_force_dirty_ = true;
        bool sameTrack = model.track.size() == prev_track_.size();
        if (sameTrack)
        {
            for (size_t i = 0; i < model.track.size(); ++i)
            {
                if (model.track[i].latitude != prev_track_[i].latitude ||
                    model.track[i].longitude != prev_track_[i].longitude)
                {
                    sameTrack = false;
                    break;
                }
            }
        }
        if (!sameTrack)
            map_force_dirty_ = true;
        // Heading-only changes rotate nothing while the effective orientation
        // is NORTH_UP (including a service fallback from a heading-up request).
        if (trackUsable(model, caps) && effectiveHeadingUp && model.heading_deg != prev_heading_deg_)
            map_data_dirty_ = true;
    }
    prev_orientation_ = model.settings.orientation;
    prev_position_valid_ = model.position_valid;
    prev_gnss_valid_ = model.gnss_valid;
    prev_fix_ = model.fix;
    prev_heading_valid_ = model.heading_valid;
    prev_heading_deg_ = model.heading_deg;
    prev_track_ = model.track;
    has_prev_model_ = true;
}

void LvglUi::Impl::updateMap(std::chrono::steady_clock::time_point now, const Model &model)
{
    if (!platform_ || !map_canvas_ || !map_mem_ || map_active_w_ <= 0 || map_active_h_ <= 0)
        return;
    if (!map_force_dirty_)
    {
        if (!map_data_dirty_)
            return;
        if (map_ever_drawn_ && now - last_map_draw_ < std::chrono::milliseconds(kMapThrottleMs))
            return;
    }
    map_force_dirty_ = false;
    map_data_dirty_ = false;
    map_ever_drawn_ = true;
    last_map_draw_ = now;

    const Capabilities caps = capabilitiesOf(model);
    const bool hasTrack = trackUsable(model, caps);
    MapOverlayRequest req;
    req.width_px = static_cast<uint16_t>(map_active_w_);
    req.height_px = static_cast<uint16_t>(map_active_h_);
    req.position_valid = hasTrack;
    req.heading_up = headingUpEnabled(model, caps);
    if (hasTrack)
    {
        req.latitude = model.track.back().latitude;
        req.longitude = model.track.back().longitude;
    }
    req.heading_deg = caps.heading ? static_cast<float>(headingDegrees(model.heading_deg)) : 0.0f;

    // The request always carries the locally requested mode.  The service may
    // answer with a usable overlay in a different orientation (e.g. NORTH_UP
    // fallback); record what it actually returned so renderMap and change
    // detection both follow the returned overlay.heading_up flag.
    MapOverlay overlay = platform_->fetchMapOverlay(req);
    const bool overlayReady = overlayUsable(&overlay, map_active_w_, map_active_h_);
    last_overlay_valid_ = overlayReady;
    last_overlay_heading_up_ = overlayReady && overlay.heading_up;
    renderMap(static_cast<uint16_t *>(map_mem_), map_active_w_, map_active_h_, model, &overlay);
    lv_obj_invalidate(map_canvas_);
}

void LvglUi::Impl::updateAll(const Model &model, std::chrono::steady_clock::time_point now)
{
    const Capabilities caps = capabilitiesOf(model);
    updateTopbar(model, caps);
    updateRide(model, caps);
    updateRoute(model, caps);
    updateControl(model);
    detectMapChanges(model);
    if (page_ == Page::Route)
        updateMap(now, model);
}

// -----------------------------------------------------------------------------
// Public Impl entry points
// -----------------------------------------------------------------------------
void LvglUi::Impl::update(const Model &model)
{
    if (!disp_)
        return;
    advanceTick();
    const auto now = std::chrono::steady_clock::now();
    if (!splash_active_)
    {
        if (editing_)
        {
            applied_settings_ = model.settings;
        }
        else if (model.settings.brightness_percent != applied_settings_.brightness_percent
                 || model.settings.auto_dim != applied_settings_.auto_dim
                 || model.settings.orientation != applied_settings_.orientation)
        {
            applied_settings_ = model.settings;
            preview_settings_ = model.settings;
        }
    }
    if (splash_active_)
        updateSplashProgress(now);
    if (splash_active_)
    {
        renderNow();
        return;
    }
    const Model render_model = buildRenderModel(model);
    updateAll(render_model, now);
    renderNow();
}

std::optional<Command> LvglUi::Impl::handleInput(const InputEvent &event)
{
    if (!disp_)
        return std::nullopt;
    if (event.type != KeyEventType::ShortPress && event.type != KeyEventType::LongPress)
        return std::nullopt;
    const bool isShort = event.type == KeyEventType::ShortPress;
    const bool isLong = event.type == KeyEventType::LongPress;
    if (event.key != Key::Key0 && event.key != Key::Key2 && event.key != Key::Key3
        && event.key != Key::Key4 && event.key != Key::Key5)
        return std::nullopt;
    // Physical directions: P00/Key3 up, P03/Key2 down, P02/Key5 left,
    // P05/Key0 right and P01/Key4 center.  Up/right mean "more/next" in an
    // editor; left/right switch top-level pages outside the editor.
    const bool up = event.key == Key::Key3;
    const bool down = event.key == Key::Key2;
    const bool left = event.key == Key::Key5;
    const bool right = event.key == Key::Key0;
    const bool ok = event.key == Key::Key4;

    if (splash_active_)
    {
        if (isShort && !ok)
            finishSplash();
        return std::nullopt;
    }

    if (isLong)
    {
        if (nav_mode_ != NavMode::Browse || page_ != Page::Ride || !ok)
            return std::nullopt;
        setNavigationMode(static_cast<int>(NavMode::ResetConfirm));
        return std::nullopt;
    }
    if (!isShort)
        return std::nullopt;
    if (nav_mode_ == NavMode::ResetConfirm)
    {
        setNavigationMode(static_cast<int>(NavMode::Browse));
        if (ok)
            return Command{CommandType::ResetTimer};
        return std::nullopt;
    }
    if (nav_mode_ == NavMode::Edit)
    {
        if (ok)
        {
            const auto command = commitCommand();
            finishEdit(true);
            return command;
        }
        adjustValue((up || right) ? 1 : -1);
        return std::nullopt;
    }
    if (left)
    {
        if (page_ == Page::Ride)
            showPage(Page::Control);
        else if (page_ == Page::Route)
            showPage(Page::Ride);
        else
            showPage(Page::Route);
        return std::nullopt;
    }
    if (right)
    {
        if (page_ == Page::Ride)
            showPage(Page::Route);
        else if (page_ == Page::Route)
            showPage(Page::Control);
        else
            showPage(Page::Ride);
        return std::nullopt;
    }
    if (page_ == Page::Control)
    {
        if (up)
            selectRow(-1);
        else if (down)
            selectRow(1);
        else
            beginEdit();
        return std::nullopt;
    }
    if (up || down)
        return std::nullopt;
    if (page_ == Page::Ride)
        return Command{CommandType::ToggleTimer};
    return cycleOrientation(1);
}

// =============================================================================
// LvglUi: thin pimpl shell
// =============================================================================
LvglUi::LvglUi() = default;
LvglUi::~LvglUi() = default;

bool LvglUi::initialize(Platform &platform, uint16_t width, uint16_t height)
{
    if (impl_)
    {
        impl_->shutdown();
        impl_.reset();
    }
    auto next = std::make_unique<Impl>();
    if (!next->initialize(platform, width, height))
    {
        next->shutdown();
        return false;
    }
    impl_ = std::move(next);
    return true;
}

void LvglUi::update(const Model &model)
{
    if (impl_)
        impl_->update(model);
}

std::optional<Command> LvglUi::handleInput(const InputEvent &event)
{
    if (!impl_)
        return std::nullopt;
    return impl_->handleInput(event);
}

void LvglUi::shutdown()
{
    if (!impl_)
        return;
    impl_->shutdown();
    impl_.reset();
}

} // namespace Hmi::Ui
