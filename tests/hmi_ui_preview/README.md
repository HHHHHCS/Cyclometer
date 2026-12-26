# HMI portrait host preview

Standalone host CMake project that compiles the real `LvglUi` and a host
`Ui::Platform`. It drives the production five-way input mapping and writes
240×320 PPM frames. It is not part of the ESP-IDF build.

## Theme and layout

The palette is strictly `#000000` ink and `#FFFFFF` paper. Text and rounded
edges may be antialiased into neutral gray, but no pixel may have R != G or G
!= B. The flush path keeps the production `neutral_lut_`; canvas art is
hard-thresholded ink/paper.

- **Ride**: inverse SPEED hero, DISTANCE/TIME pair, full-width ALTITUDE strip,
  header/status pills, and fixed footer key labels.
- **Route**: portrait map (220×146) with ROUTE/status overlays, three-column
  metrics strip, and footer.
- **Control**: three 52 px rows. The selected row uses an ink outline and
  indicator; the editor temporarily covers the list.
- **Splash**: 120×102 emblem canvas and progress bar, removed after 1250 ms.
- **Footer**: three action hints for the physical LEFT/RIGHT/OK keys. Control
  shows `UP/DN SELECT` above the list; RESET confirmation hides the right hint.

## Five keys

The physical board has five usable XL9555 inputs: P00/KEY3, P01/KEY4,
P02/KEY5, P03/KEY2, P05/KEY0. P04 is grounded at the five-way switch common
and is excluded from scanning.

| Physical direction | Input | UI key | Function |
| --- | --- | --- | --- |
| center | P01/KEY4 | `Key4` | confirm/select/save; short toggles timer on Ride, long opens reset confirmation |
| up | P00/KEY3 | `Key3` | previous row / increase value |
| down | P03/KEY2 | `Key2` | next row / decrease value |
| left | P02/KEY5 | `Key5` | previous page / decrease value |
| right | P05/KEY0 | `Key0` | next page / increase value |

- Page cycle (left = previous, right = next): Ride -> Route -> Control -> Ride.
- **Ride**: confirm short = pause/resume timer; confirm long = reset
  confirmation; up/down are ignored. Long direction presses are ignored.
- **Route**: confirm toggles map orientation; up/down ignored.
- **Control browse**: up/down move focus (wrap), left/right change page,
  confirm enters edit.
- **Control edit**: up/right increase and down/left decrease brightness
  (clamped to 40/60/80/100); on AUTO-DIM or MAP ORIENTATION any direction
  toggles the preview; confirm commits one command and returns to the list.
- **Reset confirmation**: confirm emits `ResetTimer`; any direction cancels.
- Splash: any direction short press skips it; confirm does not.
- `Press`, `None`, and other legacy keys produce no command.

## Reproduce

```bash
cd /mnt/d/workspace/ai_agent_ws/deepseek_harness/h_cyclometer_from_wsl
source /home/hcs/esp/master/esp-idf/export.sh

# Build and run the interaction/render assertions. Frame output is explicit.
cmake -S tests/hmi_ui_preview -B tests/hmi_ui_preview/build_wsl -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DHMI_PREVIEW_LV_MEM_KB=128
cmake --build tests/hmi_ui_preview/build_wsl --parallel 8
tests/hmi_ui_preview/build_wsl/hmi_ui_preview \
  --out-dir /mnt/d/workspace/ai_agent_ws/deepseek_harness/hmi_previews_portrait_ppm
```

The binary exits nonzero if any check fails. It prints buffer accounting and
`[OK] portrait 240x320 render and five-key checks passed` on success.
Diagnostic frames are written under `diagnostics/` inside `--out-dir`.

To build and convert PPM→PNG plus palette checks in one command (requires
Pillow and cmake/ninja in PATH):

```bash
python3 tests/hmi_ui_preview/render_previews.py --clean \
  --out-dir /mnt/d/workspace/ai_agent_ws/deepseek_harness/hmi_previews_portrait
```

`HMI_PREVIEW_LV_MEM_KB` must be an integer >= 32. A 64 KiB build can be
checked with a separate build directory and output folder.

## Checks

- `LvglUi::initialize()` accepts 240×320 and rejects 320×240.
- 1250 ms splash, all five key directions, ignored legacy keys/raw Press, long
  press rules, edit preview/save, reset cancel/confirm, map orientation
  fallback, and shutdown/idempotent re-init.
- All three Platform allocations are freed on shutdown; peak includes the
  splash buffer and reallocations are balanced.
- Every captured frame is 240×320 and has no chromatic pixel (R==G==B).

## Frames

`splash`, `ride`, `ride_nofix`, `ride_paused`, `reset_confirm`, `route`,
`route_plain`, `route_nofix`, `control`, `edit_brightness`, `edit_autodim`,
`edit_orientation`, `reinit_ride`, `reinit_ride_ready`, `reinit_control` are
the main captures. `diagnostics/route_north_expected.ppm` and
`diagnostics/route_fallback.ppm` are orientation diagnostics (not part of the
main set). `reinit_ride` captures the second splash; `reinit_ride_ready` is
after skipping it.

## Files

- `lv_conf.h` — host LVGL 8.4: RGB565, 128 KiB default heap, Montserrat
  12/14/16/18/20/24/40, canvas/arc/bar, neutral theme overrides, no
  OS/FS/log/GPU/snapshot.
- `preview_platform.{hpp,cpp}` — 240×320 framebuffer, malloc-backed buffers,
  and deterministic LSB-first 1bpp overlay imagery. Can simulate a
  NORTH_UP fallback while a heading-up overlay was requested.
- `main.cpp` — portrait sample model, five-key state-machine assertions,
  reset-edit flows, buffer balance, orientation fallback pixel equality, and
  frame capture. `--out-dir` controls all outputs.
- `render_previews.py` — optional build/run/PPM→PNG convenience wrapper.
