#pragma once

#include "ui_types.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

// Host implementation of Hmi::Ui::Platform.  It owns a 240x320 RGB565 frame
// buffer and implements large UI buffers with malloc/free.  The optional 1bpp
// map overlay is a deterministic synthetic street pattern used only to exercise
// and preview the real overlay drawing path.
class PreviewPlatform final : public Hmi::Ui::Platform
{
public:
    static constexpr int kWidth = 240;
    static constexpr int kHeight = 320;

    bool present(const Hmi::Ui::Rect &area, const uint16_t *rgb565_pixels) override;
    void *allocateBuffer(size_t bytes) override;
    void freeBuffer(void *ptr) override;
    Hmi::Ui::MapOverlay fetchMapOverlay(const Hmi::Ui::MapOverlayRequest &request) override;

    void setOverlayEnabled(bool enabled) { overlay_enabled_ = enabled; }
    bool overlayEnabled() const { return overlay_enabled_; }

    // Diagnostics for service-orientation mismatch: when enabled, a usable
    // overlay is returned with heading_up=false (roads rendered north-up) even
    // if the request asked for heading-up.
    void setOverlayHeadingUpFallback(bool enabled) { overlay_heading_up_fallback_ = enabled; }
    bool overlayHeadingUpFallback() const { return overlay_heading_up_fallback_; }

    const std::vector<uint16_t> &framebuffer() const { return fb_; }
    uint32_t presentCalls() const { return present_calls_; }
    uint32_t overlayRequests() const { return overlay_requests_; }
    uint32_t overlayReady() const { return overlay_ready_; }
    uint32_t allocations() const { return allocations_; }
    uint32_t frees() const { return frees_; }
    uint64_t allocatedBytes() const { return allocated_bytes_; }
    uint64_t peakAllocatedBytes() const { return peak_alloc_bytes_; }
    uint64_t bytesStillAllocated() const { return live_bytes_; }
    void clearFramebuffer() { std::fill(fb_.begin(), fb_.end(), 0); }

    bool writePpm(const std::string &path) const;

private:
    std::vector<uint16_t> fb_ = std::vector<uint16_t>(static_cast<size_t>(kWidth) * kHeight, 0);
    std::unordered_map<void *, size_t> block_sizes_;
    bool overlay_enabled_ = false;
    bool overlay_heading_up_fallback_ = false;
    uint32_t present_calls_ = 0;
    uint32_t overlay_requests_ = 0;
    uint32_t overlay_ready_ = 0;
    uint32_t allocations_ = 0;
    uint32_t frees_ = 0;
    uint64_t allocated_bytes_ = 0;
    uint64_t peak_alloc_bytes_ = 0;
    uint64_t live_bytes_ = 0;
};
