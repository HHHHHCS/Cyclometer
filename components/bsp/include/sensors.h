#pragma once


#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif  /* __cplusplus */

enum GNSSDevID
{
    /* default device */
    GNSS_DEV_0,
    GNSS_DEV_ID_MAX,
};

enum IMUDevID
{
    IMU_DEV_0,
    IMU_DEV_ID_MAX,
};

enum MagDevID
{
    MAG_DEV_0,
    MAG_DEV_ID_MAX,
};

typedef struct ImuRawSample
{
    int64_t timestamp_us;
    float accel_mps2[3];
    float gyro_dps[3];
    int16_t mag_raw[3];
    float temperature_c;
    float pressure_pa;
    uint8_t mag_reachable;
    uint8_t mag_valid;
    uint8_t mag_overflow;
    int8_t mag_status_code;
    uint8_t pressure_valid;
} ImuRawSample;

/* One AK09918 measurement. `raw` keeps the sign-extended HXL..HZH counts and
 * `microtesla` the same sample scaled by the AK09918 sensitivity of
 * 0.15 uT/LSB. `drdy` / `overflow` mirror the ST1 status bits of the sample,
 * `valid` is 1 only for a fresh reading without magnetic overflow, and `st2`
 * is the raw ST2 byte that was read to release the measurement. */
typedef struct MagRawSample
{
    int16_t raw[3];
    float microtesla[3];
    uint8_t drdy;
    uint8_t overflow;
    uint8_t valid;
    uint8_t st2;
} MagRawSample;

int gnss_dev_init(const enum GNSSDevID dev_id);
void gnss_dev_deinit(const enum GNSSDevID dev_id);
int gnss_dev_read_noblock(const enum GNSSDevID dev_id,
                            char *data,
                            uint32_t data_len);

/* Returns the configured GNSS UART pins (uart_set_pin() semantics: tx_pin is
 * the ESP output to the module RX, rx_pin is the ESP input from the module TX),
 * or -1 when the device has no configuration. */
void gnss_dev_get_uart_pins(int *tx_pin, int *rx_pin);

int imu_dev_init(const enum IMUDevID dev_id);
void imu_dev_deinit(const enum IMUDevID dev_id);
int imu_dev_read_sample(const enum IMUDevID dev_id,
                        ImuRawSample *sample);

int mag_dev_init(const enum MagDevID dev_id);
void mag_dev_deinit(const enum MagDevID dev_id);
int mag_dev_read_sample(const enum MagDevID dev_id,
                        MagRawSample *sample);

#ifdef __cplusplus
}
#endif  /* __cplusplus */
