#include "preview_platform.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <utility>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;

void setOverlayBit(Hmi::Ui::MapOverlay &ov, int x, int y)
{
    if (x < 0 || y < 0 || x >= static_cast<int>(ov.width_px) || y >= static_cast<int>(ov.height_px))
        return;
    const size_t rowBytes = (static_cast<size_t>(ov.width_px) + 7u) / 8u;
    // OfflineMapService packs 1bpp rows LSB first: bit 0 is the left-most pixel.
    ov.pixels[static_cast<size_t>(y) * rowBytes + static_cast<size_t>(x >> 3)] |=
        static_cast<uint8_t>(1u << (x & 7));
}

void overlayLine(Hmi::Ui::MapOverlay &ov, int x0, int y0, int x1, int y1)
{
    // Bresenham, 1bpp pixels.  Endpoints may lie outside the canvas; clipping is
    // done by setOverlayBit after the DDA, with a bounded number of steps.
    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (int guard = 0; guard < 4096; ++guard)
    {
        if (x0 >= 0 && y0 >= 0 && x0 < static_cast<int>(ov.width_px) && y0 < static_cast<int>(ov.height_px))
            setOverlayBit(ov, x0, y0);
        if (x0 == x1 && y0 == y1)
            break;
        const int e2 = 2 * err;
        if (e2 >= dy)
        {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx)
        {
            err += dx;
            y0 += sy;
        }
        if ((x0 < -8 && sx < 0) || (x0 > static_cast<int>(ov.width_px) + 8 && sx > 0) ||
            (y0 < -8 && sy < 0) || (y0 > static_cast<int>(ov.height_px) + 8 && sy > 0))
            break;
    }
}

// Project a local, screen-oriented road point (relative to canvas centre) to
// map pixels, rotating with the requested heading-up angle just as the UI's
// track projection does.
std::pair<int, int> roadPoint(double lx, double ly, int w, int h, bool headingUp, double headingDeg)
{
    const double theta = headingUp ? headingDeg * kPi / 180.0 : 0.0;
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double sx = w * 0.5 + lx * c + ly * s;
    const double sy = h * 0.5 - lx * s + ly * c;
    return {static_cast<int>(std::lround(sx)), static_cast<int>(std::lround(sy))};
}

void roadCurve(Hmi::Ui::MapOverlay &ov, const std::vector<double> &xs, const std::vector<double> &ys, int w, int h,
               bool headingUp, double headingDeg, double thickness)
{
    if (xs.size() < 2 || xs.size() != ys.size())
        return;
    for (size_t i = 0; i + 1 < xs.size(); ++i)
    {
        for (int t = 0; t < static_cast<int>(thickness); ++t)
        {
            const auto a = roadPoint(xs[i], ys[i] + t, w, h, headingUp, headingDeg);
            const auto b = roadPoint(xs[i + 1], ys[i + 1] + t, w, h, headingUp, headingDeg);
            overlayLine(ov, a.first, a.second, b.first, b.second);
        }
    }
}

// Deterministic synthetic "offline roads" preview for fetchMapOverlay.  This is
// preview imagery only and never enters the UI implementation.
Hmi::Ui::MapOverlay makeSyntheticOverlay(const Hmi::Ui::MapOverlayRequest &req, bool headingUp)
{
    Hmi::Ui::MapOverlay ov;
    ov.state = 1;
    ov.width_px = req.width_px;
    ov.height_px = req.height_px;
    ov.heading_up = headingUp; // orientation actually used for the synthetic roads
    const int w = req.width_px;
    const int h = req.height_px;
    const size_t rowBytes = (static_cast<size_t>(w) + 7u) / 8u;
    ov.pixels.assign(rowBytes * static_cast<size_t>(h), 0);
    const bool up = headingUp;

    // Portrait: a lengthwise arterial plus shorter curved cross streets.
    struct Sweep
    {
        double base;
        double slope;
        double amp;
        double phase;
        double freq;
        int samples;
        double thickness;
    };
    const Sweep sweeps[] = {
        {0.28, -0.085, 0.023, 0.4, 0.93, 40, 2.0},
        {0.69, 0.055, 0.016, 1.8, 0.72, 32, 1.0},
        {0.89, -0.04, 0.014, 2.7, 0.65, 28, 1.0},
    };
    for (const Sweep &sw : sweeps)
    {
        std::vector<double> xs, ys;
        for (int i = 0; i <= sw.samples; ++i)
        {
            const double u = static_cast<double>(i) / sw.samples;
            const double lx = (u - 0.5) * w;
            const double ly = ((sw.base + sw.slope * (u - 0.5)) + sw.amp * std::sin(u * 2.0 * kPi * sw.freq + sw.phase) - 0.5) * h;
            xs.push_back(lx);
            ys.push_back(ly);
        }
        roadCurve(ov, xs, ys, w, h, up, req.heading_deg, sw.thickness);
    }

    // A fan of slightly bowed cross streets.
    const double columns[] = {0.13, 0.31, 0.49, 0.67, 0.85};
    for (double p : columns)
    {
        std::vector<double> xs, ys;
        const int samples = 24;
        for (int i = 0; i <= samples; ++i)
        {
            const double v = static_cast<double>(i) / samples;
            const double u = p + 0.035 * std::sin(v * kPi * 1.25 + p * 8.0);
            xs.push_back((u - 0.5) * w);
            ys.push_back((v - 0.5) * h);
        }
        roadCurve(ov, xs, ys, w, h, up, req.heading_deg, 1.0);
    }
    return ov;
}
} // namespace

bool PreviewPlatform::present(const Hmi::Ui::Rect &area, const uint16_t *rgb565_pixels)
{
    if (!rgb565_pixels)
        return false;
    const int x1 = std::max<int>(0, area.x1);
    const int y1 = std::max<int>(0, area.y1);
    const int x2 = std::min<int>(kWidth, area.x2);
    const int y2 = std::min<int>(kHeight, area.y2);
    if (x1 >= x2 || y1 >= y2)
        return false;
    const int w = x2 - x1;
    for (int y = y1; y < y2; ++y)
    {
        const uint16_t *src = rgb565_pixels + static_cast<size_t>(y - y1) * static_cast<size_t>(x2 - x1);
        std::memcpy(&fb_[static_cast<size_t>(y) * kWidth + x1], src, static_cast<size_t>(w) * sizeof(uint16_t));
    }
    ++present_calls_;
    return true;
}

void *PreviewPlatform::allocateBuffer(size_t bytes)
{
    if (bytes == 0)
        return nullptr;
    void *ptr = std::malloc(bytes);
    if (!ptr)
        return nullptr;
    ++allocations_;
    allocated_bytes_ += bytes;
    live_bytes_ += bytes;
    peak_alloc_bytes_ = std::max(peak_alloc_bytes_, live_bytes_);
    block_sizes_[ptr] = bytes;
    return ptr;
}

void PreviewPlatform::freeBuffer(void *ptr)
{
    if (!ptr)
        return;
    auto it = block_sizes_.find(ptr);
    if (it != block_sizes_.end())
    {
        live_bytes_ -= it->second;
        block_sizes_.erase(it);
    }
    ++frees_;
    std::free(ptr);
}

Hmi::Ui::MapOverlay PreviewPlatform::fetchMapOverlay(const Hmi::Ui::MapOverlayRequest &request)
{
    ++overlay_requests_;
    if (!overlay_enabled_ || !request.position_valid || request.width_px == 0 || request.height_px == 0 ||
        request.width_px > 1024 || request.height_px > 1024)
        return Hmi::Ui::MapOverlay{};
    ++overlay_ready_;
    // The synthetic service normally honours the request, but can be asked to
    // simulate its NORTH_UP fallback: the returned flag and the generated road
    // bitmap then both use north-up regardless of request.heading_up.
    const bool effectiveHeadingUp = request.heading_up && !overlay_heading_up_fallback_;
    return makeSyntheticOverlay(request, effectiveHeadingUp);
}

bool PreviewPlatform::writePpm(const std::string &path) const
{
    std::ofstream out(path, std::ios::binary);
    if (!out)
        return false;
    out << "P6\n" << kWidth << " " << kHeight << "\n255\n";
    std::vector<uint8_t> rgb(static_cast<size_t>(kWidth) * kHeight * 3u);
    for (size_t i = 0; i < fb_.size(); ++i)
    {
        const uint16_t c = fb_[i];
        const uint8_t r5 = static_cast<uint8_t>((c >> 11) & 0x1Fu);
        const uint8_t g6 = static_cast<uint8_t>((c >> 5) & 0x3Fu);
        const uint8_t b5 = static_cast<uint8_t>(c & 0x1Fu);
        rgb[i * 3 + 0] = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
        rgb[i * 3 + 1] = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
        rgb[i * 3 + 2] = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
    }
    out.write(reinterpret_cast<const char *>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
    return static_cast<bool>(out);
}
