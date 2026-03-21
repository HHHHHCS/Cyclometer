#pragma once

#include <stdint.h>

#include "imu/imu_cfg.h"
#include "sensors.h"

#ifdef __cplusplus
extern "C" {
#endif

int gy91_init(const IMUCommConfig *comm_cfg);
void gy91_deinit(const IMUCommConfig *comm_cfg);
int gy91_read_sample(const IMUCommConfig *comm_cfg,
                     ImuRawSample *sample);

#ifdef __cplusplus
}
#endif
