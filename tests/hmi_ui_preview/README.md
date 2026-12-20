# HMI UI host preview

Standalone host-side CMake project that compiles the **real** UI sources
(`components/apps/hmi/ui/lvgl/lvgl_ui.cpp`) against the repository's LVGL 8.4
checkout and renders real frames through `Hmi::Ui::LvglUi` and a host
`Platform`. It is not part of the ESP-IDF build.

## Theme: high-contrast paper-white / ink-black

The UI palette is strictly `#000000` ink and `#FFFFFF` paper. There are no
blue-gray, lime, green, amber, cyan or red constants, no gradients, no shadows
and no grey fills/borders. Hierarchy comes from type size, spacing, 1 px ink
outlines and solid ink inverted blocks:

- RIDE: the SPEED hero card is ink with paper text/bar (the single large dark
  block); maps and statistics are paper with ink text. TIME inverts to an ink
  card with paper `PAUSED` title/dot/time when the timer is paused.
- ROUTE: paper map, thin ink overlay roads, dashed ink grid/radar, thick ink
  track with a paper casing, marker = ink ring + paper ring + ink core.
- CONTROL: selected row is an ink block with paper label/value/indicator;
  keycaps are ink with paper key labels.
- GPS: 3D and 2D are paper capsules with ink text; no fix (`GPS --`) is an ink
  capsule with paper text. `NO FIX` map pill uses the same inversion; states are
  expressed by wording/shape, never colour.
- Splash: paper background, ink disc, white dial arc/pulse, ink title/subtitle
  and a paper progress track with ink fill.

Map and splash canvases are software-rasterised and then hard-thresholded to
strict pure ink/paper pixels. LVGL still antialiases text/rounded edges; the
flush path maps every presented pixel to the nearest RGB565 code whose 8-bit
expansion has `R == G == B`, so antialiasing stays chroma-free (only neutral
gray on glyph/rounded-corner edges). The preview test asserts every PNG pixel
has `R == G == B` and reports pure black/white vs neutral-gray ratios.

## Default settings (sunlight policy)

`Ui::Settings` defaults to `brightness_percent = 100`, `auto_dim = false`,
`orientation = HeadingUp`. The preview models use these defaults: `control.png`
shows `BRIGHTNESS 100%`, `AUTO-DIM OFF`, `MAP ORIENTATION HEADING UP`.
`CycleBrightness` wraps through `{40, 60, 80, 100}` (100 -> 40 next), so
`control_edited.png` shows the applied commands `40%`, `ON`, `NORTH UP` with the
third row selected.

## Reproduce from a clean tree (WSL)

```bash
cd /home/hcs/ai_agent/workspace/h_cyclometer_devel/h_cyclometer

# Default: 128 KiB LVGL heap, 11 final PNGs in hmi_previews.
python3 tests/hmi_ui_preview/render_previews.py --clean

# 64 KiB low-memory check (use a separate PNG dir so final 128 KiB PNGs stay intact).
python3 tests/hmi_ui_preview/render_previews.py --clean --mem-kb 64 --out-dir /tmp/hmi64_previews
```

- CMake configures/builds `tests/hmi_ui_preview/build` (Ninja when available)
  and links the static LVGL library plus `lvgl_ui.cpp`, `preview_platform.cpp`
  and `main.cpp`.
- `render_previews.py --mem-kb N` passes `-DHMI_PREVIEW_LV_MEM_KB=N` to CMake.
  The cache variable defaults to `128`; the value is added as the compile
  definition `HMI_PREVIEW_LV_MEM_KB=${HMI_PREVIEW_LV_MEM_KB}` on both
  `lvgl_host` (C) and `hmi_ui_preview` (C++). The binary prints `total=` from
  LVGL's `lv_mem_monitor()` (`65536` for `--mem-kb 64`, `131072` for 128).
- `build/hmi_ui_preview` drives real 20 ms ticks and real `InputEvent`s through
  `LvglUi`. PPM frames are written to `tests/hmi_ui_preview/out/`
  (`out/diagnostics/` holds diagnostic-only frames and is never converted into
  the final PNG directory).
- Pillow converts each 320x240 PPM to PNG in
  `/mnt/d/workspace/ai_agent_ws/deepseek_harness/hmi_previews/`
  (`D:\\workspace\\ai_agent_ws\\deepseek_harness\\hmi_previews\\` on Windows).
  Override with `--out-dir`.

### Direct CMake equivalent for the 64 KiB check

```bash
cmake -S tests/hmi_ui_preview -B tests/hmi_ui_preview/build_64 -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DHMI_PREVIEW_LV_MEM_KB=64
cmake --build tests/hmi_ui_preview/build_64 --parallel 8
tests/hmi_ui_preview/build_64/hmi_ui_preview --out-dir tests/hmi_ui_preview/out64
```

`HMI_PREVIEW_LV_MEM_KB` must be an integer >= 32; CMake fails early otherwise.
`build*/` and `out*/` are git-ignored; remove `build_64`/`out64` after the check.

## Files

- `lv_conf.h` — host LVGL 8.4 config (RGB565, 128 KiB default heap, Montserrat
  12/14/16/18/20/24/40, canvas/arc/bar, dark theme base styles fully overridden
  by the UI, no OS/FS/log/GPU/snapshot). `LV_MEM_SIZE` follows
  `HMI_PREVIEW_LV_MEM_KB` defined by CMake.
- `preview_platform.{hpp,cpp}` — framebuffer `present`, malloc-backed
  `allocateBuffer`, and an optional deterministic synthetic 1bpp road overlay
  (LSB-first per byte, matching `OfflineMapService`). The preview sets
  `MapOverlay::heading_up` to the orientation actually used for the road bitmap
  and can simulate a NORTH_UP fallback (`setOverlayHeadingUpFallback`).
- `main.cpp` — sample model (40-point West Lake track), real-time splash
  timing, page/key command checks, buffer-balance checks, PNG frame capture and
  pixel-level orientation assertions. Scenario D asserts that a heading-up
  request answered with `overlay.heading_up == false` renders pixel-identically
  to an explicit NORTH_UP frame (north-up track, marker and roads), and that
  heading-only changes do not refetch/rotate in that fallback while they do
  refresh a real heading-up overlay within the 250 ms throttle.
- `render_previews.py` — one-command configure/build/run/PPM→PNG driver
  (`--mem-kb`, `--out-dir`, `--clean`, `--jobs`). It rejects any frame with a
  pixel where `R != G` or `G != B`, and prints pure-black/white vs neutral-gray
  percentages for every PNG.

## Map orientation contract

`LvglUi` always sends the locally requested orientation in
`MapOverlayRequest::heading_up`. A returned usable overlay is authoritative:
`renderMap` rotates the track projection by `heading` only when
`overlay.heading_up` is true (and heading is valid); `false` keeps track and
marker north-up so they match the service-rendered bitmap. Without a usable
overlay the previous local request behavior is unchanged. `detectMapChanges`
uses the last applied usable overlay orientation to decide whether
heading-only changes are map-dirty.

## Frames

Exactly 11 final PNGs: required `splash.png`, `ride.png`, `route.png`,
`control.png`, `ride_nofix.png`; extra evidence `control_edited.png`,
`ride_paused.png`, `ride_northup.png`, `route_plain.png`, `route_nofix.png`,
`reinit_ride.png`.

`control.png` shows the default settings `100%` / `OFF` / `HEADING UP`;
`control_edited.png` shows the post-command state `40%` / `ON` / `NORTH UP`.
`ride_paused.png` shows the inverted ink PAUSED time card. `route.png` enables
the synthetic 1bpp overlay (overlay.heading_up=true) to exercise the road path;
`route_plain.png` shows the procedural dashed ink world-grid fallback.
`ride_nofix.png` and `route_nofix.png` show the dashed ink radar/crosshair
standby scope, `SEARCHING FOR GPS` hint, inverted `GPS --`/`NO FIX` capsules and
graceful `--` values. `out/diagnostics/route_overlay_fallback.ppm` is the extra
fallback diagnostic frame, kept out of the final 11 PNGs.

`build*/`, `out*/` and PPMs are local build artifacts and are git-ignored.
