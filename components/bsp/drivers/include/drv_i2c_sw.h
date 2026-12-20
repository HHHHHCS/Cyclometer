#pragma once

#include <stdint.h>

#include "drv_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Software (bit-bang) I2C master backend.
 *
 * Provides an independent I2C master path for logical buses that are not
 * wired to a hardware I2C controller, e.g. the AK09918 magnetometer on the
 * new board (SCL = IO9, SDA = IO10). drv_i2c routes DEVICE_I2C_PORT_2 here;
 * DEVICE_I2C_PORT_0/1 keep using the hardware controllers.
 *
 * Electrical assumptions (the board must provide them, this backend cannot):
 *   - SDA and SCL are open-drain lines pulled up to the bus rail.
 *   - Internal GPIO pull-ups are enabled when requested, but they are too
 *     weak for 400 kHz; external pull-ups (typ. 2.2k..10k) are required.
 *   - Each pin runs as GPIO_MODE_INPUT_OUTPUT_OD: level 0 drives the line
 *     low, level 1 releases it to the pull-up (high-Z, never a strong high).
 *
 * Timing: SCL is derived from DeviceI2CConfig.clk_speed_hz with microsecond
 * granularity, so the effective rate is a rounded-down approximation of the
 * requested rate.
 *
 * Threading: no internal locking. Callers must hold the drv_i2c bus-manager
 * lock (drv_i2c does) so a software bus is never driven concurrently.
 *
 * Return codes mirror drv_i2c:
 *   0 success, 1 invalid argument, 2 bus error (address NACK / data NACK /
 *   clock-stretch or bus-free timeout), 3 internal error, 5 not initialized.
 */

int drv_i2c_sw_init(const struct DeviceI2CConfig *config);
void drv_i2c_sw_deinit(void);

int drv_i2c_sw_write(uint8_t dev_addr,
                     const uint8_t *data,
                     uint32_t data_len,
                     uint32_t timeout_ms);

int drv_i2c_sw_read(uint8_t dev_addr,
                    uint8_t *data,
                    uint32_t data_len,
                    uint32_t timeout_ms);

int drv_i2c_sw_write_read(uint8_t dev_addr,
                          const uint8_t *write_data,
                          uint32_t write_data_len,
                          uint8_t *read_data,
                          uint32_t read_data_len,
                          uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
