# test_bsp - standalone BSP flow test / device monitor

Standalone ESP-IDF app that exercises every BSP device without the production
application. It shares the repo `components/` via `EXTRA_COMPONENT_DIRS`.

## Build / flash / monitor

```
cd tests/test_bsp
idf.py -B build_test_bsp reconfigure   # first time, or after adding sources
idf.py -B build_test_bsp build flash monitor
```

Exit the monitor with `Ctrl-]`.

## Menu

- `1`  FLOW TEST: init/read every device once, prints one
  `[PASS]`/`[FAIL] <device>: <detail>` line per device and a
  `flow test: N passed, M failed` summary.
- `2`  storage   `3` sdcard   `4` display   `5` input
- `6`  power     `7` imu      `8` mag       `9` gnss
- `10` buzzer

The numbered entries initialize the selected device once, print a short
`stream: <device> live data` header, then print only that device's live data
line every ~1 s until `q` is pressed (imu/mag stream at ~10 Hz) with no per-tick
re-init. `m` or `?` returns to the menu; `q` at the menu is a no-op reprint. If
a device fails to initialize, a `[FAIL]` line is printed and the menu is shown
again. Device failures are reported and never abort the app.
