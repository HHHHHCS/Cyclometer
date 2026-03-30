#pragma once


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

int gnss_dev_init(const enum GNSSDevID dev_id);
void gnss_dev_deinit(const enum GNSSDevID dev_id);
int gnss_dev_read_noblock(const enum GNSSDevID dev_id,
                            char *data,
                            uint32_t data_len);

int imu_dev_init(const enum IMUDevID dev_id);
void imu_dev_deinit(const enum IMUDevID dev_id);
int imu_dev_read_sample(const enum IMUDevID dev_id,
                        ImuRawSample *sample);

#ifdef __cplusplus
}
#endif  /* __cplusplus */
