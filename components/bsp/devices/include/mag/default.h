#pragma once

#include <stdint.h>

#include "mag/mag_cfg.h"

#include "sensors.h"

#ifdef __cplusplus
extern "C" {
#endif

/* AK09918 bring-up on its own pin-muxed soft I2C bus (port 2, SCL=IO9,
 * SDA=IO10). mag_default_init() probes the candidate 7-bit addresses from
 * get_mag_probe_addr_list(), uses the first one that ACKs, and emits exactly
 * one bring-up log line with port / SCL / SDA / chosen address and the raw
 * WHO_AM_I (reg 0x00) + company-ID (reg 0x01) values. */
int mag_default_init(void);
void mag_default_deinit(void);

/* 1 once init has bound a responsive address, 0 otherwise. */
int mag_default_is_ready(void);

/* 7-bit address chosen at bring-up, or 0 when not ready. */
uint8_t mag_default_get_addr_7bit(void);

/* Run one single-measurement conversion and return it in `sample`.
 * `sample->drdy` is 1 only when a DRDY was actually observed while polling ST1
 * (so it is 0 on the ret 3/4/5 paths); `sample->overflow` is the HOFL bit of the
 * ST2 byte of the frame that was read (0 when no frame was read); `sample->st2`
 * is the raw ST2 byte, left at 0 when the ST2 read failed. ST2 is read after
 * every burst attempt, including the failure exits, to release the part's
 * measurement data lock.
 * Return codes: 0 = fresh non-overflow sample, 1 = not initialized or bad
 * argument, 2 = CNTL2 trigger write failed (device absent or bus error),
 * 3 = ST1 read failed, 4 = DRDY timeout (no new data), 5 = data burst read
 * failed, 6 = magnetic overflow (ST2 HOFL set), `sample->valid` is 0 in that
 * case while raw/microtesla still carry the overflowing frame.
 * Never blocks boot: an absent device fails at the trigger write, and a present
 * device blocks for at most the bounded DRDY retry budget (~60 ms). */
int mag_default_read_sample(MagRawSample *sample);

#ifdef __cplusplus
}
#endif
