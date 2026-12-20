# SD on IO36/37 Decision (D11)

## Status

- Decision note for the microSD (SDMMC 4-bit) wiring on the home-built ESP32-S3-WROOM-1U-N16R8 board.
- Current board wiring: `CLK=IO36, CMD=IO37, DAT0=IO40, DAT1=IO41, DAT2=IO39, DAT3=IO38`.
- Conclusion-first, four options below. Sources are quoted verbatim with page references.

## Conclusion

The SD bus **cannot stay on IO36/IO37** on this module: the N16R8 octal PSRAM die is bonded to
IO35/IO36/IO37 and official docs forbid other use ("not available for other uses"; "Do not use the pins
connected to in-package flash/PSRAM for any other purposes"; "GPIO33 ~ GPIO37 are occupied and cannot
be used for other functions"). Take route 1 (best value) or route 2 (keeps full 8 MB PSRAM); route 3
(disable PSRAM) has **no official support** and is dominated by both.

## Sources

- Module: ESP32-S3-WROOM-1 & WROOM-1U Datasheet v1.8, Table 3-1 note b, printed p.12 —
  "pins IO35, IO36, and IO37 are connected to the Octal SPI PSRAM and are not available for other uses."
- Chip: ESP32-S3 Series Datasheet v2.2, §2.6 Table 2-14, printed p.31 —
  "Notice: Do not use the pins connected to in-package flash/PSRAM for any other purposes."
- Chip: ESP32-S3 Series Datasheet v2.2, §2.3.5, printed p.26 —
  "GPIO33, GPIO34, GPIO35, GPIO36, GPIO37: ... can be GPIO pins if the chip is not connected to flash
  or PSRAM in 8-line SPI mode." (Condition is board wiring; the R8 in-package PSRAM violates it.)
- ESP Hardware Design Guidelines, Schematic Checklist - ESP32-S3 (source: Espressif Hardware Design
  Guidelines, online "latest" edition; the local copy carries no URL and the version is not pinned,
  so this quotation is corroborating only) —
  "GPIO33 ~ GPIO37 are occupied and cannot be used for other functions."

## Route 1 — Swap module to ESP32-S3-WROOM-1U-N16R2 (Quad PSRAM)  [recommended]

- Same `1U` package/size, drop-in; 16 MB flash + 2 MB (Quad SPI) PSRAM (module DS Table 1-2).
- Set `CONFIG_SPIRAM_MODE_OCT` -> `QUAD`; IDF QUAD pins are CLK30/CS26/D0 31/D1 32/D2 27/D3 28
  (`esp_quad_psram_defs_ap.h:65-72`), i.e. **never IO33-37** -> SD wiring becomes legal.
- Evidence strength: **high-confidence inference** (module DS does not verbatim state "R2 frees
  IO35-37"; the octal note b is scoped to R8/R16V, and QUAD IDF pin maps confirm).
- Cost: PSRAM 8 MB -> 2 MB; no PCB rework.
- Risk: **ESP32-S3R2 is EOL**, replaced by **ESP32-S3RH2** (still 2 MB Quad SPI PSRAM) (chip DS v2.2
  Table 1-1 and the EOL list, `cd_00.txt:16`, `cd_12.txt:32`). Confirm the PCN and the module
  ordering code with the vendor before ordering.

## Route 2 — Rewire SD off IO33-37 (keep 8 MB PSRAM)

- **Minimum rewire (concrete): CLK -> IO1, CMD -> IO2. DAT0..DAT3 stay on IO40/IO41/IO38/IO39
  (unchanged).** Only the two bonded pads move, so the PCB change is two traces.
- Rationale for IO1/IO2: plain GPIOs, both ADC1-capable, not strapping pins, not in the SPI0/1 pad
  window IO26-32, not IO33-37. IO1/IO2 are the SDMMC slot-1 default-ish free pair outside the
  reserved windows.
- **2026-12-20 update:** ADC_BAT was found on IO2 (ADC1_CH1) and is now configured as the battery
  ADC input, so IO2 is no longer free. IO1 was not electrically connected (ADC1_CH0 read only
  leakage), so it remains free. A Route 2 rewire must leave IO2 alone and pick another free pin
  for SD CMD.
- **2026-12-20 later update:** the user rewired ADC_BAT to **IO1 (ADC1_CH0)**. Firmware
  `power_cfg.c` now samples IO1; IO2 is free again, while IO1 must stay exclusive to ADC_BAT.
- Avoid IO26-32 (in-package flash/PSRAM SPI0/1 pads, DS p.31) and IO0/IO3/IO45/IO46 (strapping,
  DS §2.3.5). IO45/IO46 also need care: IO46 has no ADC channel (see Related Limits).
- Then update `components/bsp/devices/include/sdcard/sdcard_cfg.h` (`clk_pin`/`cmd_pin` only) so the
  recorded wiring matches the board; the guard then no longer trips.
- Evidence strength: **high** (directly satisfies the datasheet rule).
- Cost: PCB rework / respin of 2 nets; keeps full 8 MB PSRAM; no firmware/PSRAM-mode change.
- 未证实: IO1/IO2 noise/signal-integrity margin at the target SDMMC clock has not been measured.

## Route 3 — Keep IO36/37 with PSRAM disabled  [MEASURED 2026-09-19, still not recommended]

Measured with ESP-IDF v6.0-dev-1489-g4e036983a7, ESP32-S3 target, config copy at
`/tmp/t17a/sdkconfig` (`# CONFIG_SPIRAM is not set`) and build tree `/tmp/t17a/build`.
Repository `sdkconfig` is unchanged (tracked, `git diff` empty). `sdkconfig.defaults` was **not
modified by this run** — it is untracked (`?? sdkconfig.defaults`) and its mtime predates this
build, but that mtime check is 未证实.

**(a) Build result — the build works.**
- `idf.py -B /tmp/t17a/build -D SDKCONFIG=/tmp/t17a/sdkconfig build` -> **rc=0**.
- `h_cyclometer.bin binary size 0xaf700 bytes = 718,592 B`, app partition 0x1F0000, 65% free.
- (PSRAM-on reference size not re-measured by this run -> 未证实; the stale `build/` artifact in the
  repo is 665,376 B and dates from an earlier run.)
- Flash: `.text` 501,998 B + data 126,384 B; DIRAM 112,163 B used.

**(b) Guard release — verified at preprocessor level.**
- Gating macro: `sdcard.c:38-42` sets `SDCARD_OCTAL_PSRAM_ENABLED` from
  `defined(CONFIG_SPIRAM) && defined(CONFIG_SPIRAM_MODE_OCT)`.
- Release path: `sdcard.c:114-121` (`if (!SDCARD_OCTAL_PSRAM_ENABLED) { ...warn...; return SDCARD_OK; }`).
- Generated `sdkconfig.h` for this build contains **no** `CONFIG_SPIRAM` token at all.
- Preprocessed `sdcardCheckWiringSafety` with this build's exact compile flags shows:
  `sdcard.c:114` -> `if (!(0))` and `sdcard.c:123` -> `if ((0))`; i.e. the refusal at
  `sdcard.c:133-149` is constant-folded away and the function returns `SDCARD_OK` for IO36/IO37.
- So under PSRAM-off the SD pin guard **does release IO36 and IO37**. This is a code-level proof
  only; it says nothing about the physical pad.

**(c) Memory feasibility — arithmetic says it fits, verdict needs on-board measurement.**
- Internal DRAM available (`dram0_0_seg` in `h_cyclometer.map`): origin `0x3fc88000`,
  length `0x53700` = **341,760 B (333.75 KiB)**.
- Static usage: DIRAM 112,163 B (`.text` 61,207 + `.bss` 38,488 + `.data` 12,468).
- Free internal heap from the map: `dram0_0_seg` end (`0x3fcdb700`) minus `_heap_start`
  (`0x3fca3710`) = **229,360 B (~224 KiB)**; the size tool reports 229,597 B remain
  (consistent within 237 B of alignment/dummy padding).
- The 229,360 B figure is a **linker-section estimate** (map-file arithmetic). The heap actually
  available at boot is determined by the runtime `heap_caps` / `soc_memory_regions` table, so the
  real value may differ slightly at runtime (未证实).
- Runtime heap demands once PSRAM is gone (every PSRAM allocation in
  `lvgl_proxy_impl.cpp` has an internal `MALLOC_CAP_8BIT` fallback, so all of it lands on internal heap):
  - LVGL partial draw buffer: 320 x 24 lines x 2 B (`kLvglDrawBufferLines = 24`) = **15,360 B**
  - mono flush bit buffer: 320*240/8 = **9,600 B**
  - `MonoFrameBuffer` bits: 320*240/8 = **9,600 B**
  - map canvas: 312 x 134 x 2 B (`content_width = 320-2*4`, `map_canvas_y = 4+54+2`,
    `map_bottom = 240-(40+4)-2`) = **83,616 B**
  - LVGL sub-total ~= **118,176 B (~115 KiB)**; the LVGL 32 KiB pool (`CONFIG_LV_MEM_SIZE_KILOBYTES=32`,
    LVGL v8.4.0) is already inside the 38,488 B `.bss`.
  - Task stacks: main 3,584 + timer 3,584 + event 2,304 + idle 1,536 x2 + key worker 3,072
    (+ TCBs) ~= **15 KiB**.
- Difference: 229,360 - 118,176 - 15,360 = **95,824 B (~93.6 KiB) headroom**.
- WiFi cost in this image is **0 B**: no `esp_wifi`/`libnet80211`/`wpa` archive member is included in
  `h_cyclometer.elf` even though `CONFIG_ESP_WIFI_ENABLED=y` (nothing in the app pulls it in).
  BLE is off (`# CONFIG_BT_ENABLED is not set`).
- **Verdict: the static/heap arithmetic fits with 95,824 B (~93.6 KiB) spare, but this is 未证实 at runtime —
  needs on-board measurement.** Not measured here: the largest-free-block fragmentation after the
  ~84 KiB contiguous map canvas + ~15 KiB draw buffer land, WiFi heap needs if WiFi is ever enabled
  (`CONFIG_ESP_WIFI_*` buffer counts are still PSRAM-era values), FATFS/wear-levelling buffers for
  the SD card itself, and DMA-capable internal pool pressure.

**(d) Why it is still not recommended.**
- The build and the guard both "work", but the PSRAM die is still physically bonded to IO35/IO36/IO37
  ("not available for other uses", module DS v1.8 Table 3-1 note b, p.12). PSRAM-off removes the
  software claim on those pads, not the bond; driving them as SDMMC CLK/CMD is still outside the
  datasheet and its behaviour is 未证实.
- You pay the full 8 MB PSRAM loss plus ~115 KiB of internal heap permanently consumed by LVGL
  buffers that were sized for PSRAM, to keep two traces.
- Not strictly eliminated by measurement — but dominated by route 2 (two-trace rewire, keeps 8 MB)
  and route 1 (drop-in module swap).

## Route 4 — Do nothing

- SD stays on IO36/IO37 -> `sdcardInit()` refuses via `SDCARD_ERR_PSRAM_PIN_CONFLICT`; **SD unusable**.
- Only acceptable as a temporary state while route 1/2 is prepared.

## Related Limits

- IO46 has no ADC channel (ADC1 = GPIO1-10, ADC2 = GPIO11-20; chip DS v2.2 Table 2-8, printed p.24),
  so the battery divider previously planned on IO46 was moved; the measured signal is on IO2
  (ADC1_CH1) as of 2026-12-20.

## Decision

Take **route 1** unless the 8 MB PSRAM budget is a hard requirement, in which case take **route 2**.
Route 4 is not viable; route 3 now has measured build/guard/heap data but is still not recommended (no datasheet support, 8 MB PSRAM lost, ~115 KiB internal heap spent on LVGL buffers). Evidence for route 1 is an inference (see strength note); route 2 is
the datasheet-backed option with no inference.
