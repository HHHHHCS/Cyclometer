# Cyclometer Worklog

This file is the long-term memory and handover note for this repository.
When a session is resumed after context compression, read this file first.

## Update Rule

- Keep newest state at the top.
- Do not delete previous entries; append and keep a clear timeline.
- Record only confirmed facts (build results, logs, decisions, blockers).

## Timeline

- 2026-03-29: Completed `OBS-3` in `main/main.cpp` by adding a low-noise `indoorckpt` supervisor line for the indoor-first checkpoint. The new line reports reviewer-friendly freshness/fallback fields only (`imu_age_ms`, `nav_age_ms`, `ride_age_ms`, `pos_valid`, `pos_age_ms`, `moving`, `heading_valid`, `fallback`) with change-or-5s-heartbeat suppression, while keeping magnetic/learner detail on the existing `hdghealth` path instead of widening the new checkpoint line. `idf.py build` passed under the ESP-IDF 6.0 environment; next QA evidence should be a short hardware capture showing `indoorckpt` on the current board.
- 2026-03-28: Completed `HDG-2` by tightening `components/apps/navigation/navigation_state_service.cpp` for the indoor-first checkpoint. `moving` is now derived from GNSS speed instead of `heading_valid`, public heading is only published from moving + position-valid GNSS true-track, and the old IMU `yaw_valid` promotion path was removed so attitude-local magnetic / learner fields remain observability-only. `idf.py build` passed under the ESP-IDF 6.0 environment, and the next concrete step is `OBS-3` to expose low-noise indoor checkpoint telemetry on top of the cleaned public heading semantics.
- 2026-03-27: Extended `MAG-3B` with a bench-only synthetic true-reference replay seam that stays source-local and observability-only. When the magnetic gate is `READY`, calibration is ready, the planar candidate is valid, and no real GNSS true-track reference is currently valid, `ImuMonitor` now feeds the existing learning path with a clearly marked bench replay reference derived from `magnetic_candidate_deg + 32 deg` for 60 samples, then forces that synthetic reference stale so the normal reset path clears learned state. Real healthy/fresh GNSS reference still remains preferred whenever valid, `hdghealth` now exposes `mag_true_ref_bench`, and `idf.py build` passed with no public `NavigationStateService.heading_deg` / `heading_valid` change.
- 2026-03-26: Completed `MAG-3B` by adding an observability-only magnetic-to-true learning seam above the accepted planar magnetic candidate. `Attitude::ImuData` now carries GNSS true-track reference validity/speed, learned `magnetic_true_offset_deg`, validation sample/error fields, and a derived true-heading candidate; `ImuMonitor` learns that offset only while the magnetic gate is `READY`, calibration is ready, the planar candidate is valid, and moving GNSS `true_track` is available, then resets the learning window whenever those eligibility gates are lost or the offset residual exceeds `15 deg`. `main/main.cpp` now surfaces the seam through `hdghealth` telemetry, `idf.py build` passed, and public `NavigationStateService.heading_deg` / `heading_valid` behavior remains unchanged.
- 2026-03-24: Completed `MAG-2B` by adding the smallest READY-gated observability-only calibration state above the accepted magnetic seam. `Attitude::ImuData` now carries `magnetic_calibration_bias`, `magnetic_calibration_ready`, and `magnetic_calibration_samples`; `ImuMonitor` accumulates planar X/Y min/max bias only while `mag_gate=READY` and resets calibration state cleanly when the gate is not ready. `idf.py build` passed and no public heading/yaw contracts were widened.
- 2026-03-24: Completed `MAG-2C` by adding an observability-only planar magnetic candidate estimate on top of the accepted gate and calibration state. `Attitude::ImuData` now carries `magnetic_candidate_deg` and `magnetic_candidate_valid`; `ImuMonitor` computes the candidate only when `mag_gate=READY` and calibration is ready, and `main/main.cpp` surfaces it only through low-noise `hdghealth` telemetry. Fresh runtime capture `/tmp/mag2c_hw_validation.log` shows `mag_cal_ready=1`, increasing `mag_cal_samples`, and intermittent valid candidate outputs such as `mag_cand_deg=285.3`, `80.5`, and `37.9` during manual horizontal rotation, while `heading_valid` remains `0` and the public contract stays unchanged.
- 2026-03-22: Completed `MAG-2A` as a validation-first healthy-sample gate above the accepted attitude-local magnetic seam. Added `MagneticGateState` (`BLOCKED` / `UNSTABLE` / `READY`) and `magnetic_healthy_streak` to `Attitude::ImuData`, implemented a 25-sample healthy window at the 10 ms IMU sample cadence, and extended `hdghealth` output with `mag_gate` and `mag_streak`. Two fresh reset-tied captures (`/tmp/mag2a_hw_validation_run1.log` and `/tmp/mag2a_hw_validation_run2_retry2.log`) now both show `mag_reachable=1 mag_valid=1 mag_overflow=0 mag_code=0 mag_gate=READY mag_streak=25`, which is sufficient to open `MAG-2B` while keeping the result observability-only and out of public heading/yaw contracts.
- 2026-03-22: Completed `MAG-OBS-1` as a low-noise observability slice on top of the accepted attitude-local magnetic seam. Added `mag_status_code` to the BSP/attitude seam, replaced the old unconditional supervisor `IMU ACCEL[...]` spam in `main/main.cpp` with concise change-driven `hdghealth state=%s heading_valid=%d moving=%d mag_reachable=%d mag_valid=%d mag_overflow=%d mag_code=%d` telemetry, and confirmed the repository still builds with `idf.py build`. Fresh runtime capture `/tmp/mag_obs1_hw_validation_retry.log` now shows low-noise `hdghealth state=MAG_OBS_ONLY ... mag_code=0` output with no `IMU ACCEL[` lines, proving the new observability path is active without widening public heading consumers.
- 2026-03-22: Completed `MAG-1B` by extending the attitude-local producer seam above the BSP raw sample boundary: `components/apps/include/attitude/imu_monitor.h` now carries observability-only magnetic facts (`magnetic_raw`, `magnetic_reachable`, `magnetic_valid`, `magnetic_overflow`), and `components/apps/attitude/imu_monitor.cpp` now copies `raw_sample.mag_*` into that seam without changing yaw, public heading, HMI, or map consumer contracts. `idf.py build` passed, and the accepted `MAG-1A` bounded blocker record (`AK8963 init unavailable, code=6`) remains preserved for later `MAG-OBS-1` / hardware investigation.
- 2026-03-22: Restored serial flashing for `MAG-1A`, successfully flashed the reviewed image to `/dev/ttyACM0`, and captured three board runs at `/tmp/mag1a_hw_validation.log`, `/tmp/mag1a_hw_validation_retry.log`, and `/tmp/mag1a_hw_validation_retry2.log`. All three captures prove the reviewed image boots far enough to keep the existing accel/gyro IMU path alive, but none of them contain any AK8963-specific success or blocker line (`reachable`, `raw sample`, `probe failed`, `unexpected WIA`, or `sample unavailable`). `MAG-1A` should therefore move from environment `blocked` to bounded `rework`: the next smallest step is to make the AK8963 path emit one unavoidable bounded outcome log at startup/sample time and rerun the same narrow hardware validation.
- 2026-03-22: Implemented the first `MAG-1A` slice in `components/bsp/devices/imu/gy91/gy91.c` and `components/bsp/include/sensors.h` by adding a bounded AK8963 aux-I2C probe/read path on top of the accepted SPI MPU9250 path, plus source-local raw magnetometer sample fields (`mag_raw`, `mag_reachable`, `mag_valid`, `mag_overflow`) in `ImuRawSample`. The new logic keeps magnetic facts below the public heading contract, logs bounded reachability/sample outcomes, and `idf.py build` passed on the reviewed image.
- 2026-03-22: `MAG-1A` hardware validation is currently blocked by host/device availability rather than a proven firmware defect. Flashing the reviewed image failed because `/dev/ttyACM0` was missing, and follow-up checks found no `/dev/ttyACM*` or `/dev/ttyUSB*` device present. Current board evidence for AK8963 reachability/raw acquisition still needs to be captured once the serial device is available again.
- 2026-03-19: Completed `OBS-2` low-noise validation on the stabilized `HMI-2` boundary. Fresh runtime capture `/tmp/obs2_hw_validation.log` now shows concise final `keyflow` lines for the sampled handled gestures with no temporary probe noise: `KEY0 SHORT -> PAGE_NEXT->SETTINGS` and `KEY3 LONG -> SETTING_SELECT`. Repository-wide source checks confirm the old temporary observability markers remain absent, so the input/observability lane is now back to a clean low-noise action-boundary shape on the accepted input-thread -> render-thread architecture.
- 2026-03-19: Completed the current-board `HMI-2` validation pass. Fresh runtime capture `/tmp/hmi2_hw_validation.log` now shows sampled handled actions crossing the explicit synchronized HMI handoff, including `KEY0 SHORT -> PAGE_NEXT->SETTINGS` and `KEY3 LONG -> SETTING_SELECT`, matching the synchronized operator observation `开机页=MAP，KEY0后=SETTINGS，KEY3长按=没有明显变化`. This confirms the condition-variable-backed wakeup path preserves the accepted `HMI-1` behavior while no longer relying only on fixed render cadence to notice queued HMI input.
- 2026-03-19: Completed the `HMI-2` render-side wakeup slice in `components/apps/hmi/lvgl_proxy_impl.cpp` and `components/apps/hmi/lvgl_proxy_input.inc`. The render thread no longer relies only on fixed `sleep_for(kRenderInterval)` cadence after draining input; it now waits on a condition-variable-backed `waitForPendingInputOrTimeout()` path that wakes early when the HMI input thread enqueues pending semantic key events, while preserving render-side ownership of `handleKeyEvent()`, router/page/action mutations, dirty flags, and all LVGL/UI work. Confirmed with targeted source checks that enqueue now notifies the render wait path, stop also wakes the render wait path for clean shutdown, and `idf.py build` passes under the ESP-IDF 6.0 environment. Narrow hardware smoke for sampled `KEY0 SHORT` / `KEY3 LONG` behavior across the synchronized handoff is still pending and should be the next validation step.
- 2026-03-19: Completed the synchronized `HMI-1` validation rerun on current hardware. Fresh runtime capture `/tmp/hmi1_hw_validation_retry2.log` now shows handled actions traversing the new input-thread -> render-thread handoff, including `KEY0 SHORT -> PAGE_NEXT->SETTINGS` and `KEY3 LONG -> SETTING_SELECT`, with additional later lines also showing `SYSTEM` and `MAP` actions (`FORCE_FULL`, `CHRONO_RESET`). This confirms that the new HMI input-consumer thread plus render-side drain path preserves sampled handled gesture behavior on real hardware and is now safe to treat as the accepted `HMI-1` baseline for the next `HMI-2` synchronization slice.
- 2026-03-19: Ran the first narrow `HMI-1` hardware smoke after flashing the reviewed two-thread HMI build, but `/tmp/hmi1_hw_validation.log` captured only IMU output and no `keyflow` lines for the prompted `KEY0 SHORT` / `KEY3 LONG` sequence. This does not yet prove a real thread-split regression, but it leaves the new input-thread -> render-thread handoff unconfirmed at runtime, so `HMI-1` should stay in bounded verification rework until a provenance-secure rerun captures either the expected handled `keyflow` lines or equally explicit before/after UI outcomes for the sampled gestures.
- 2026-03-19: Completed `HMI-1` by splitting HMI input consumption from LVGL rendering inside `components/apps/hmi/lvgl_proxy_impl.cpp` and `components/apps/hmi/lvgl_proxy_input.inc`. Added a dedicated `input_thread_` that reads buffered `InputKeyEvent` values through `input_dev_read_key_event()` and hands them to the render side through a small mutex-protected HMI queue, while `renderLoop()` now drains only pending HMI events and remains the sole owner of `handleKeyEvent()`, router changes, dirty flags, refresh policy changes, and LVGL/UI mutation. Confirmed with targeted source-ownership checks that the new input thread does not call LVGL APIs or touch render-owned state, and confirmed the repository still builds with `idf.py build` under the ESP-IDF 6.0 environment. Hardware validation of the new two-thread HMI handoff is still pending and should be covered by the next narrow smoke step before `HMI-2`.
- 2026-03-19: Completed `INP-2` by exposing an explicit buffered key-event read boundary on top of the `INP-1` deferred worker path. Added public `input_dev_read_key_event()` in `components/bsp/include/input.h`, added device-layer `input_default_dequeue_key_event()` in `components/bsp/devices/include/input/default.h`, and turned `input_dev_poll_key_event()` / `input_default_poll_key_event()` into compatibility wrappers that delegate to the new read/dequeue path instead of owning any scan cadence. Updated the current HMI consumer in `components/apps/hmi/lvgl_proxy_input.inc` to read buffered semantic events through `input_dev_read_key_event()` without changing page/action routing, confirmed the repository still builds with `idf.py build` under the ESP-IDF 6.0 environment, and captured a narrow hardware confirmation at `/tmp/inp2_hw_validation_retry.log` showing sampled runtime behavior still works on the new boundary (`KEY0 SHORT -> PAGE_NEXT->SYSTEM`, `KEY3 LONG -> FORCE_FULL`).
- 2026-03-19: Completed the current-board `INP-1` hardware validation pass after flashing the reviewed build to `/dev/ttyACM0`. Serial capture `/tmp/inp1_hw_validation_retry.log` now shows preserved handled-key behavior on hardware, including `KEY0 SHORT -> PAGE_NEXT->SETTINGS`, repeated `KEY3 LONG -> SETTING_SELECT`, multiple `KEY3 SHORT` setting mutations on `SET_INVERT` / `SET_ORIENTATION`, `SYSTEM` page `FORCE_FULL`, and `MAP` page `CHRONO_TOGGLE`, which confirms the deferred worker path preserves real `SHORT` / `LONG` action delivery through the existing HMI consumer. The capture missed the boot-time `XL9555 key input initialized (...)` banner because the USB serial path dropped and re-opened during reset, so the active `timed worker` mode is inferred from the checked-in default `INPUT_DEFAULT_XL9555_INT_GPIO=-1` plus the absence of any in-repo override rather than from a directly captured startup line.
- 2026-03-18: Completed `INP-1` by moving XL9555 key wake/read/classification ownership into `components/bsp/devices/input/default.c` worker context. `input_default_poll_key_event()` is now a dequeue-only compatibility wrapper, a dedicated driver worker owns I2C scan cadence plus `PRESS` / `SHORT` / `LONG` generation, the default build uses timed-worker fallback when `INPUT_DEFAULT_XL9555_INT_GPIO` is left unset (`-1`), and an optional notify-only GPIO ISR path is now available for future verified INT wiring. Added queue locking for cross-task dequeue safety and confirmed the repository still builds with `idf.py build` under the ESP-IDF 6.0 environment.
- 2026-03-15: Per the bounded `OBS-1` comparison/recovery step, restored only the temporary shared input-boundary `keyqueue stage=dequeue key=%s event=%s duration_ms=%u` proof log in `components/bsp/devices/input/default.c` on top of the current clean source. Reintroduced only the small local key/event name helpers needed for that one dequeue log, left all HMI files and diagnostics untouched, preserved queue/event semantics, and confirmed the repository still builds with `idf.py build` under the ESP-IDF 6.0 environment.
- 2026-03-15: Completed `OBS-1C` by removing the temporary shared input-boundary `keyqueue stage=dequeue ...` proof log from `components/bsp/devices/input/default.c` and deleting the now-unused local key/event name helpers that existed only for that proof path. No replacement diagnostics were added, input queue behavior and event generation semantics were left unchanged, and `idf.py build` passed again under the ESP-IDF 6.0 environment.
- 2026-03-15: Completed the bounded `OBS-1B` downstream cleanup slice by removing the temporary HMI-local `keyclass`, `keydispatch`, and `keyhandle` markers from `components/apps/hmi/lvgl_proxy_input.inc` while keeping the upstream shared-boundary `keyqueue` proof line untouched in `components/bsp/devices/input/default.c`. The non-value `keyflow` branch is now back at `INFO`, the value-change `keyflow` branch remains at `INFO`, and no routing, BSP, SPI, map, magnetometer, or `main.cpp` behavior was changed in this slice.
- 2026-03-15: Started `OBS-1A` by adding exactly one warning-level dequeue-boundary diagnostic in `components/bsp/devices/input/default.c` inside `input_default_poll_key_event()`. The new `keyqueue stage=dequeue key=%s event=%s duration_ms=%u` marker is emitted only for dequeued non-`INPUT_KEY_EVENT_NONE` events, uses only boundary facts already present there, keeps scope out of HMI/routing/timing changes, and the repository still builds with `idf.py build` under the ESP-IDF 6.0 environment.
- 2026-03-15: For one bounded `OBS-1` localization step, added exactly one warning-level `keyclass stage=eligible page=%s key=%s press=%s` marker in `components/apps/hmi/lvgl_proxy_input.inc` immediately after successful `input_dev_poll_key_event()` return and before the `INPUT_KEY_EVENT_NONE` break in `pollInputEvents()`. The new marker is gated to `SHORT` / `LONG` only, and the existing warning-level `keydispatch`, `keyhandle`, and non-value `keyflow` markers remain in place with no BSP/scan-loop logging or provenance marker added.
- 2026-03-15: For one bounded `OBS-1` localization step, replaced the hidden DEBUG-only `keycrumb stage=handle` breadcrumb in `components/apps/hmi/lvgl_proxy_input.inc` with exactly one visible warning-level `keyhandle stage=handle page=%s key=%s press=%s` marker at the same `handleKeyEvent()` site, still gated to `SHORT` / `LONG` only. The current warning-level non-value `keyflow` change remains in place, and no `keyrecv`, `keyprobe`, `keydiag`, provenance marker, or BSP/poll-boundary diagnostic was reintroduced.
- 2026-03-15: For one bounded `OBS-1` verification step, changed only the final non-value `keyflow` emission in `components/apps/hmi/lvgl_proxy_input.inc` from `PLATFORM_LOGI` to `PLATFORM_LOGW`. The value-change `keyflow ... value=%s->%s` branch remains at `INFO`, and no `keyrecv`, `keyprobe`, `keydiag`, provenance marker, or other diagnostic path was added in this step.
- 2026-03-15: Added one hidden DEBUG-only `keycrumb stage=handle page=%s key=%s press=%s` breadcrumb inside `components/apps/hmi/lvgl_proxy_input.inc` immediately after the `INPUT_KEY_EVENT_NONE` early return in `handleKeyEvent()`, gated to `SHORT` / `LONG` only. Visible `keyflow` lines were left unchanged, and temporary `keyrecv` / `keyprobe` diagnostics were not reintroduced.
- 2026-03-15: Prepared the final low-noise `OBS-1` rerun by removing only the temporary HMI-local `keyrecv stage=handle` and `keyprobe stage=pre_emit` diagnostics from `components/apps/hmi/lvgl_proxy_input.inc`. The remaining `keyflow` log format, routing, and action/value semantics were left unchanged for the final one-line-per-gesture hardware recheck.
- 2026-03-15: Completed final `OBS-1` cleanup by removing the temporary HMI-local `keydiag` receive diagnostic from `components/apps/hmi/lvgl_proxy_input.inc`, removing the temporary boot-time provenance marker from `main/main.cpp`, and narrowing `SETTING_SELECT` / `SYSTEM_SELECT` telemetry back to single-line `keyflow` actions without `value=...->...` payloads. The existing `keyflow` format for real setting/system value changes remains unchanged, and `idf.py build` passed again under the ESP-IDF 6.0 environment.
- 2026-03-14: Completed `OBS-1` app-layer key/action telemetry in `components/apps/hmi/lvgl_proxy_input.inc`. Handled `SHORT_PRESS` / `LONG_PRESS` gestures now emit single-line `keyflow` logs at the HMI action boundary with stable `page/key/press/action` fields, plus `value=before->after` only when settings or refresh policy actually change; no raw `PRESS` / scan-loop logging, input timing, queue sizing, map-service APIs, or heading/magnetometer behavior changed. Added a small `UIStore::currentSettings()` helper for before/after snapshots and confirmed the slice still builds with `idf.py build` under the ESP-IDF 6.0 environment.
- 2026-03-10: Completed `SPI-1` by making the IMU SPI auto-probe policy explicit in `imu_cfg`: the ordered policy now resolves `SPI_PRIMARY -> SPI_SWAPPED` via a dedicated helper instead of indirect `DEFAULT + hard-coded fallback` logic in `default.c`, `IMU_COMM_CFG_DEFAULT` remains `IMU_COMM_CFG_SPI_PRIMARY`, fallback must remain distinct from the first probe, and `idf.py build` still passes. Confirmed blocker remains limited board evidence for formalizing swapped-first as a hardware default; next concrete steps stay on `OBS-1` and later queued heading / magnetometer work after this checkpoint.
- 2026-03-09: Completed `MAP-3` thin-slice HMI integration. `OfflineMapService` now exposes an HMI-safe viewport request/response API with separate package-health (`READY` / `PACKAGE_MISSING` / `PACKAGE_INVALID` / `PACKAGE_CORRUPT`) and per-request viewport status (`VIEW_READY` / `VIEW_UNAVAILABLE` / `OUT_OF_COVERAGE`), validates the fixed manifest bbox, and returns a minimal service-owned `1bpp` synthetic road-skeleton overlay for in-coverage requests. The map page now carries current lat/lon plus `heading_valid`, falls back to north-up when heading is invalid, queries the service directly during map refresh, draws the offline overlay beneath the existing live track, and still builds cleanly with `idf.py build`.
- 2026-03-09: Added the first `OfflineMapService` runtime skeleton under `components/apps/navigation`; it now resolves the fixed package root from `storage_dev_get_base_path(STORAGE_DEV_0)`, classifies startup package health as `READY` / `PACKAGE_MISSING` / `PACKAGE_INVALID` / `PACKAGE_CORRUPT` via required-file, manifest, and shallow binary sanity checks, and starts before HMI without failing app startup only because the offline package is not ready.
- 2026-03-09: Completed docs-only `MAP-1C` extension in `docs/offline-map/MAP-1-yuhang-package-contract.md`; locked the `OfflineMapService -> HMI` handoff boundary with package statuses (`READY`, `PACKAGE_MISSING`, `PACKAGE_INVALID`, `PACKAGE_CORRUPT`), per-request viewport statuses (`VIEW_READY`, `VIEW_UNAVAILABLE`, `OUT_OF_COVERAGE`), explicit heading-valid vs heading-invalid orientation handling, and a non-leak rule that keeps HMI blind to `/data/YHMAP/` paths, filenames, manifest keys, tile IDs, byte offsets, and parser-internal file errors.
- 2026-03-09: Completed docs-only `MAP-1B` extension in `docs/offline-map/MAP-1-yuhang-package-contract.md`; added an explicit package budget (`1348 KiB`, well below the locked `<= 8 MiB` cap), one reviewer-traceable WGS84 lookup example (`tile_id=65` for `lat=30.2940`, `lon=119.9860`), and failure rules for missing/invalid/out-of-coverage/corrupt package states while keeping HMI insulated from `/data/YHMAP/` details.
- 2026-03-09: Added docs-only `MAP-1A` contract at `docs/offline-map/MAP-1-yuhang-package-contract.md`; confirmed the fixed Yuhang pilot package root `/data/YHMAP/` with `MANIFEST.JSN`, `TILES.BIN`, and `LMARK.BIN`, kept HMI behind the future service boundary, and left capacity math / worked lookup / failure rules for `MAP-1B`.
- 2026-03-09: Confirmed `MAP-1` will stay a thin-slice offline map contract on the existing `/data` FATFS path: one active Yuhang pilot package, one resolution, north-up/world-coordinate data, `1bpp` road skeleton + sparse landmarks, and a conservative storage cap; next step is a docs-first contract with lookup examples before runtime code.
- 2026-03-07: Clarified that `h_cyclometer` should be treated as an in-process project; repository README was adjusted to describe the current state as ongoing, evolving work rather than a stabilized product snapshot.
- 2026-03-07: Initialized local git metadata for this working tree and switched to branch `ai/h-cyclometer-onboarding` so the requested branch-based workflow can proceed; no business code changed in this step.
- 2026-03-07: Replaced the stale ESP-IDF sample `README.md` with project-specific documentation covering architecture, current milestone, build flow, key paths, and known next steps.
- 2026-03-06: Current implementation stage is now shifted from HMI/display stabilization to Yuhang pilot navigation data path: storage + navigation snapshot + persisted ODO/TRIP are in place, and the next active target is the offline map service/package for the Future Sci-Tech City / Cangqian core area.
- 2026-03-06: Added BSP storage layer (`storage_dev_*`) with NVS init + FATFS mount on `vfs` partition; `boardInit()` now mounts storage before apps startup.
- 2026-03-06: Added `NavigationStateService` to fuse current GNSS and IMU outputs into unified navigation snapshots, and added `OdoTripService` with persisted `ODO/TRIP` metrics on NVS.
- 2026-03-06: Switched HMI input boundary from raw `GNSSData/ImuData` to `NavigationState/RideMetrics`; map page bottom bar now shows `TRIP` and `ODO`.
- 2026-03-06: Built, flashed, and verified new storage/navigation/odo path on hardware; startup log `/tmp/nav_odo_boot_v2.log` shows `Storage ready`, `Navigation state service started`, `ODO/TRIP service started`, and stable runtime.
- 2026-03-06: Added container-layout hardening for LVGL pages: cleared root/page/panel paddings and scroll flags to avoid theme-default content offset that can appear as whole-page right/down clipping.
- 2026-03-06: Rebuilt/flashed after container padding fix and captured boot log `/tmp/lvgl_proxy_map_fit_v2_boot.log` (startup remains stable).
- 2026-03-06: Fixed map overflow risk by switching map-canvas layout from hardcoded size (`312x150`) to resolution-adaptive geometry computed from top/bottom panel positions; rebuilt and flashed successfully.
- 2026-03-06: Captured post-fix boot log at `/tmp/lvgl_proxy_map_fit_boot.log`; confirms normal startup (`ST7789 ready`, `XL9555 key input initialized`, `LVGL proxy started`).
- 2026-03-06: Ran 30s key-check serial capture (`/tmp/lvgl_proxy_keycheck.log`) while exercising `KEY0/KEY1/KEY3`; runtime remained stable but current firmware emits no key-action telemetry in serial output (mostly IMU stream), so key behavior cannot be confirmed from logs alone.
- 2026-03-06: Flashed latest firmware to `/dev/ttyACM0` successfully; boot/runtime logs captured via non-interactive serial read because `idf_monitor` requires interactive TTY in current CLI environment.
- 2026-03-06: Captured new boot log after current changes at `/tmp/lvgl_proxy_split_boot.log`; confirms `LVGL proxy started`, `XL9555 key input initialized`, and runtime stability with continuous IMU stream.
- 2026-03-06: Continued LVGL proxy modular split by extracting internal sections into submodules: `lvgl_proxy_router.inc`, `lvgl_proxy_store.inc`, `lvgl_proxy_input.inc`, `lvgl_proxy_map.inc`, then rebuilt successfully.
- 2026-03-06: Split oversized HMI implementation unit by moving `LvglProxy::Impl`-heavy code into `components/apps/hmi/lvgl_proxy_impl.cpp`; kept `lvgl_proxy.cpp` as lightweight shim.
- 2026-03-06: Reconfigured CMake and rebuilt after source split (`idf.py reconfigure build` passed).
- 2026-03-06: Enhanced `SYSTEM` page diagnostics in LVGL proxy: added selectable actions (`FULL` / `RST` / `POL`), improved refresh-status visibility (`pending/last/policy`), and added flush error counter display.
- 2026-03-06: Updated system-page key behavior: `KEY1` now cycles diagnostic item selection; `KEY3` short/long execute selected action and alternate action.
- 2026-03-06: Rebuilt successfully after system diagnostics action-state update (`idf.py build` passed with ESP-IDF 6.0 environment).
- 2026-03-06: Added e-ink friendly display API in BSP (`display_dev_submit_mono_region`, `display_dev_commit`) and adapted current ST7789 backend as compatibility implementation.
- 2026-03-06: Extended LVGL proxy UI routing from 2 pages to 3 pages (`MAP` / `SETTINGS` / `SYSTEM`) and added system diagnostics page for backend/refresh/flush/heap observability.
- 2026-03-06: Added richer binary map overlays: scale bar and breadcrumb markers on top of existing track/arrow rendering.
- 2026-03-06: Built, flashed, and verified boot/runtime stability after system-page and mono-backend changes (`/tmp/lvgl_proxy_system_boot.log`).
- 2026-03-06: Refactored HMI architecture so `HmiMonitor` is now an orchestrator/supervisor only; LVGL details moved into dedicated proxy module (`components/apps/hmi/lvgl_proxy.cpp`, `lvgl_proxy.hpp`).
- 2026-03-06: Implemented full-screen binary rendering path by quantizing LVGL flush output into monochrome (threshold + invert), then mapping to black/white RGB565 for current ST7789 backend.
- 2026-03-06: Added map-first UI with persistent top HUD (speed/attitude/time/chrono), plus a minimal settings page (orientation, invert, threshold), managed by Router + Store + MapMode components inside LVGL proxy.
- 2026-03-06: Added XL9555 key input device path in BSP (`input.h`, `devices/input/*`) with short/long press event generation; KEY control is now available for page/timer/settings interactions.
- 2026-03-06: Fixed runtime reboot issue (`pthread` stack overflow) by configuring LVGL render thread stack via `esp_pthread_set_cfg` (16KB); stability verified on hardware logs.
- 2026-03-06: Integrated `LVGL` into `apps` component via managed dependency (`lvgl/lvgl`), added generated lock file `dependencies.lock`, and rebuilt successfully.
- 2026-03-06: Extended display abstraction from text-only API to pixel flush API (`display_dev_get_resolution`, `display_dev_draw_bitmap`) and wired it to ST7789 backend.
- 2026-03-06: Implemented first "简洁导航风" HMI home screen in `hmi_monitor.cpp` with top-priority tiles: speed, attitude, local time (GNSS UTC+8), and ride timer.
- 2026-03-06: Added GNSS UTC fields (`utc_hour/minute/second/valid`) into `GNSSData` and parser path so UI clock can follow GNSS time source.
- 2026-03-06: Flashed and verified on hardware: logs show `ST7789 ready ...` and `HMI monitor started` with new LVGL build; startup log saved to `/tmp/lvgl_home_boot.log`.
- 2026-03-05: Read `ATK-MD0240` manual and confirmed display hardware is `ST7789` (8080/SPI capable), not I2C text panel protocol.
- 2026-03-05: Migrated display bring-up path to ST7789 over SPI (ESP-IDF `esp_lcd`), aligned with DNESP32S3 `29_pitures` example pinout (`SCLK=12`, `MOSI=11`, `DC=40`, `CS=21`).
- 2026-03-05: Updated display I2C config to XL9555 control bus (`SDA=41`, `SCL=42`, addr `0x20`) and added XL9555 power/reset sequence attempt for LCD (`SLCD_PWR`, `SLCD_RST`, `LCD_BL`).
- 2026-03-05: Verified on hardware logs that HMI starts and display driver reports `ST7789 ready` then `ST7789 bring-up frame rendered`; startup log saved to `/tmp/display_st7789_bringup.log`.
- 2026-03-05: SPI GY-91 bring-up debug milestone completed on hardware. Confirmed primary mapping (`MOSI=6`,`MISO=5`) fails with `WHO_AM_I=0xFF`; swapped mapping (`MOSI=5`,`MISO=6`) succeeds and `IMU monitor started` with continuous sample logs.
- 2026-03-05: Fixed IMU SPI fallback selection bug in `imu_cfg.h`: `DEFAULT` enum alias was placed before `MAX`, making `IMU_COMM_CFG_MAX` and `IMU_SPI_ATTR_ID_MAX` incorrect and causing swapped config lookup to return NULL.
- 2026-03-05: Corrected SPI host abstraction mapping for ESP32-S3 in `drv_spi.h` (`DEVICE_SPI_HOST_2=1`, `DEVICE_SPI_HOST_3=2`) to match ESP-IDF `spi_host_device_t` values.
- 2026-03-05: Confirmed linker blocker (`gy91_comm_*` undefined) was resolved after rebuilding with proper ESP-IDF environment and refreshed build graph; `drv_spi.c` and `gy91_comm.c` are now part of `libbsp.a`.
- 2026-03-05: Removed duplicate global `/home/hcs/AGENTS.md`; keep single canonical global rules at `/home/hcs/.config/opencode/AGENTS.md`.
- 2026-03-05: Added global config rule file at `/home/hcs/.config/opencode/AGENTS.md` as canonical OpenCode global instruction location.
- 2026-03-05: Added global `/home/hcs/AGENTS.md` and repo `/home/hcs/code/h_cyclometer/AGENTS.md` to enforce `WORKLOG.md`-first session continuity.

## Current Snapshot (2026-03-06)

### Goal

1. Keep layered architecture (`main -> apps -> bsp`) and low coupling.
2. Auto-start GNSS, IMU, and HMI at boot.
3. Move GY-91 communication to SPI via communication adapter layer.
4. Validate pin mapping for SPI (`SCK=IO4`, `CS=IO7`, auto-swap `IO5/IO6` for MISO/MOSI when needed).
5. Use ST7789 SPI panel path with LVGL UI on 320x240 home screen.

### Working Rules

- Communication language: Chinese.
- Keep `bsp` structure restricted to:
  - `bsp/devices`
  - `bsp/drivers`
  - `bsp/include`
- `bsp/drivers` uses C-style abstract interfaces.
- `apps` uses C++ and hides private implementation details (PImpl).
- Avoid temporary log-level code edits; prefer SDK config.
- Solve one issue at a time.

### Confirmed Findings

- GNSS UART and parsing path are functional; NMEA sentences are received.
- Cases with `RMC=V` / `GGA fix=0` were observed (no fix), but data path is alive.
- ESP32-S3 GPIO Matrix allows flexible I2C mapping; IO4/IO5 worked for IMU I2C tests.
- IMU over I2C previously succeeded (`WHO_AM_I`, accel, gyro all valid).
- BMP280 pressure path has been integrated and verified over I2C.
- SPI primary mapping currently reads `WHO_AM_I=0xFF` on GY-91 (`MOSI=6`,`MISO=5`).
- SPI swapped mapping works (`MOSI=5`,`MISO=6`): IMU starts and accel/gyro/temperature stream is stable.
- Root cause of swapped fallback not triggering was enum ordering in `imu_cfg.h` (`DEFAULT` before `MAX`), which made swapped index out of range.
- `drv_spi.h` host ID mapping needed ESP32-S3 alignment (`SPI2_HOST=1`, `SPI3_HOST=2`).
- Display bring-up now uses ST7789 SPI path and reaches successful init on board (`ST7789 ready ...`, `ST7789 bring-up frame rendered`).
- LVGL-based HMI home screen is running and renders top-priority data blocks (speed, attitude, time, timer).
- GNSS UTC fields are now parsed and available in `GNSSData`; HMI converts to UTC+8 for the top-right clock.
- HMI now has two-page routing (`MAP` + `SETTINGS`) with key-driven interactions; settings support orientation/invert/threshold toggles.
- Full-screen output is binary-composed in LVGL flush path (black/white only semantic frame), preparing backend swap to e-ink displays.
- Display abstraction now exposes monochrome region submit + refresh commit semantics; ST7789 currently acts as compatibility backend by converting 1bpp regions to BW RGB565.
- `HmiMonitor` no longer carries LVGL implementation details; it supervises subcomponents and forwards sensor streams to LVGL proxy.
- Initial stack overflow observed after proxy refactor was fixed by explicit pthread stack configuration for the LVGL render thread.
- Runtime remains stable after adding system page and mono backend API (no reboot loop observed during boot-log capture window).
- `SYSTEM` page now supports selectable diagnostics actions (`force full`, `reset stats`, `refresh policy`) and key-driven execution (`KEY1` select, `KEY3` execute).
- Refresh diagnostics now expose pending mode, last commit mode, current policy, and flush error count for quicker backend-state inspection.
- Firmware flashing to board is successful on `/dev/ttyACM0`; startup sequence remains stable after current refactor (`System started`, continuous IMU output).
- In current non-interactive CLI session, `idf_monitor` cannot run (`requires standard input attached to TTY`), so runtime verification uses direct serial capture script instead.
- Key-flow path is wired in code (`KEY0` page switch, `KEY1` item switch, `KEY3` execute), but serial logs currently do not expose key events/actions; direct screen-side observation is required unless key telemetry logs are added.
- Map canvas geometry is now adaptive to actual panel resolution and reserved HUD/footer space, avoiding hardcoded 320x240 assumptions that can push content outside visible area.
- Besides map sizing, theme/default LVGL container paddings can shift child content; root/page/panel padding reset is now enforced in UI construction to keep coordinates pixel-anchored.
- Board storage capability is now confirmed in running firmware path: `16MB` flash partitioned as `NVS(24KB) + FATFS(10MB) + SPIFFS(4MB)` and `8MB` PSRAM available at boot.
- `boardInit()` now mounts storage successfully before app startup; runtime log confirms `Storage ready base=/data partition=vfs`.
- Navigation service and ODO/TRIP service both start successfully on hardware and are connected into the HMI path.
- First-boot NVS namespace absence for `ride` no longer emits noisy warnings after storage read-path cleanup.
- The next milestone has been narrowed to the Yuhang pilot offline map path (`12km x 12km`, Future Sci-Tech City / Cangqian core area), not nationwide or full-city multiscale coverage.

### Completed Work

- Refactored monitor architecture (`GNSSMonitor`, `ImuMonitor`, `HmiMonitor`) with clearer lifecycle and subscription flow.
- Reorganized BSP directories (`driver -> drivers`, `sensors -> devices`) and updated build wiring.
- Added `platform_abstraction` for log/time/sync middleware.
- Implemented I2C bus manager with reference counting and bus lock abstraction.
- Restored `main` startup flow to standard auto-start behavior.
- Added barometer field in sensor aggregate and validated pressure logging.
- Confirmed SPI communication adapter (`gy91_comm`) and SPI driver (`drv_spi`) are compiled and linked in `bsp`.
- Fixed SPI fallback configuration index bug in `imu_cfg.h` (enum `MAX` calculation).
- Validated runtime auto-fallback from primary SPI pin map to swapped pin map on real hardware.
- Replaced display I2C-text protocol path with ST7789 SPI bring-up path in `components/bsp/devices/display/i2c_text_display.c`.
- Added `esp_lcd` dependency for BSP component and switched display config pins/address to XL9555 control path.
- Added LVGL dependency in `components/apps/idf_component.yml` and linked `apps` component to `lvgl`.
- Added display pixel flush abstraction APIs and connected them to ST7789 draw path.
- Implemented LVGL home UI and data binding in `components/apps/hmi/hmi_monitor.cpp`.
- Added GNSS UTC field extraction in `components/apps/location/gnss_data_parser.cpp` / `.../gnss_data_parser.h`.
- Added BSP input API and XL9555 key scan/event implementation (`components/bsp/include/input.h`, `components/bsp/devices/input/default.c`, `components/bsp/devices/input/input.c`).
- Refactored HMI composition boundary: `components/apps/hmi/hmi_monitor.cpp` now orchestrates only, while `components/apps/hmi/lvgl_proxy.cpp` encapsulates UI rendering/state/routing.
- Implemented binary map page + settings page and key interactions in LVGL proxy, with chrono controls and settings changes.
- Verified runtime stability after increasing LVGL proxy thread stack (`esp_pthread` config).
- Added system page rendering and diagnostics labels in LVGL proxy.
- Added e-ink style display commit API path in BSP and connected LVGL flush callback to mono-region submission.
- Added map scale bar and breadcrumb overlays under binary visual style.
- Added `SYSTEM` page diagnostic action workflow (selection + execution) and refresh policy toggle (`AUTO`/`FULL_ONLY`) in LVGL proxy.
- Extended flush stats bookkeeping with full/partial commit split and error counting; integrated into system diagnostics UI labels.
- Split overly large `lvgl_proxy.cpp` implementation into `lvgl_proxy_impl.cpp` to keep composition entrypoint slimmer and easier to navigate.
- Further modularized `lvgl_proxy_impl.cpp` into internal submodules (`router`/`store`/`input`/`map`) while preserving behavior and build output.
- Flashed and boot-verified the refactored build on hardware; latest log artifact saved as `/tmp/lvgl_proxy_split_boot.log`.
- Updated map page layout to dynamic canvas sizing (based on `display_width_`/`display_height_`) and adjusted map rendering helpers to use runtime canvas dimensions.
- Cleared LVGL root/page/panel padding + scroll flags to prevent whole-map page offset/clipping caused by container default styles.
- Added BSP storage device abstraction and mounted internal FATFS volume at `/data` during board initialization.
- Added `NavigationStateService` (`apps/navigation`) and `OdoTripService` (`apps/ride`) with singleton/subscriber pattern consistent with existing monitors.
- Refactored HMI subscriptions to consume `NavigationState` and `RideMetrics`; map HUD now includes `TRIP` and `ODO` readout on the bottom panel.
- Built, flashed, and boot-verified the new storage/navigation/ride pipeline on hardware.

### In Progress

- SPI path is operational with fallback to swapped MOSI/MISO mapping.
- Primary SPI mapping still fails probe (`WHO_AM_I=0xFF`) and needs hardware/default-policy decision.
- LVGL UI now provides `MAP` / `SETTINGS` / `SYSTEM` pages; system page diagnostics are actionable but still only software-observability level.
- Full key-interaction behavior on `SYSTEM` page still needs explicit human key-press validation session (current run verified boot/runtime stability only).
- Serial-side key observability is currently insufficient for remote validation because no key event/action logs are emitted.
- Binary output now flows through mono-region submit API, but true e-ink hardware backend (full/partial waveform timing) is still pending.
- Offline map page integration now exists as a thin slice: `OfflineMapService` returns package-health-aware viewport responses and the map page can render a service-owned synthetic road skeleton beneath live track, but real `TILES.BIN` decode, landmark extraction, and richer viewport behavior are still pending.
- ODO/TRIP service exists and persists data, but trip-reset UI action and richer ride-state presentation are not wired into the page flow yet.
- Current blocker is no longer storage or ride metrics; it is the absence of an offline map package format, tile index, and landmark query path for the Yuhang pilot area.

### Immediate Next Steps

1. Decide SPI policy: keep current fallback behavior or switch default mapping to swapped (`MOSI=5`,`MISO=6`) for this board revision.
2. If primary mapping is required, verify physical wiring/solder orientation and retest until `WHO_AM_I` is valid on primary pins.
3. Add `OfflineMapService` and Yuhang trial package format for the `12km x 12km` Future Sci-Tech City / Cangqian core area (`1bpp tile + landmark index`).
4. Replace the synthetic `MAP-3` viewport overlay with real `TILES.BIN` / `LMARK.BIN` decode and then add sparse landmark rendering on top of the current live-track canvas.
5. Wire user-facing trip control (reset/select) into system or map page input flow.
6. Implement true e-ink backend driver using new mono API (`submit_mono_region + commit`) with panel-specific full/partial refresh timing.
7. Add backend-identification query path in BSP so `SYSTEM` page can display actual backend capability/state (not only static compatibility text).
8. Add low-noise key/action telemetry (or conditional debug logs) for remote serial validation of system-page interactions without relying only on on-screen observation.
9. If pressure is required in SPI mode, plan dedicated barometer path (separate I2C handling) and validate.

### Key Paths

- `main/main.cpp`
- `components/bsp/CMakeLists.txt`
- `components/bsp/drivers/include/drv_spi.h`
- `components/bsp/drivers/drv_spi.c`
- `components/bsp/devices/include/imu/imu_cfg.h`
- `components/bsp/devices/imu/imu_cfg.c`
- `components/bsp/devices/include/imu/gy91_comm.h`
- `components/bsp/devices/imu/gy91/gy91_comm.c`
- `components/bsp/devices/imu/gy91/gy91.c`
- `components/bsp/devices/imu/default.c`
- `components/bsp/include/display.h`
- `components/bsp/devices/display/display.c`
- `components/bsp/devices/display/i2c_text_display.c`
- `components/apps/hmi/hmi_monitor.cpp`
- `components/apps/hmi/lvgl_proxy.cpp`
- `components/apps/hmi/lvgl_proxy_impl.cpp`
- `components/apps/hmi/lvgl_proxy_router.inc`
- `components/apps/hmi/lvgl_proxy_store.inc`
- `components/apps/hmi/lvgl_proxy_input.inc`
- `components/apps/hmi/lvgl_proxy_map.inc`
- `components/apps/hmi/lvgl_proxy.hpp`
- `components/bsp/include/input.h`
- `components/bsp/include/storage.h`
- `components/bsp/devices/input/default.c`
- `components/bsp/devices/input/input.c`
- `components/bsp/devices/storage/storage.c`
- `components/bsp/devices/storage/default.c`
- `components/apps/location/include/gnss_data_parser.h`
- `components/apps/location/gnss_data_parser.cpp`
- `components/apps/include/navigation/navigation_state_service.h`
- `components/apps/navigation/navigation_state_service.cpp`
- `components/apps/include/ride/odo_trip_service.h`
- `components/apps/ride/odo_trip_service.cpp`

### Useful Logs

- `/tmp/imu_baro_probe.log`
- `/tmp/imu_io45_test.log`
- `/tmp/gnss_sentence_probe.log`
- `/tmp/gnss_after_antenna*.log`
- `/tmp/imu_spi_swapped_ok.log`
- `/tmp/display_st7789_bringup.log`
- `/tmp/lvgl_home_boot.log`
- `/tmp/lvgl_proxy_binary_boot.log`
- `/tmp/lvgl_proxy_binary_boot_v2.log`
- `/tmp/lvgl_proxy_system_boot.log`
- `/tmp/lvgl_proxy_split_boot.log`
- `/tmp/lvgl_proxy_keycheck.log`
- `/tmp/lvgl_proxy_map_fit_boot.log`
- `/tmp/lvgl_proxy_map_fit_v2_boot.log`
- `/tmp/nav_odo_boot.log`
- `/tmp/nav_odo_boot_v2.log`
