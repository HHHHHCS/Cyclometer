#pragma once

#include <stdint.h>

#include "imu/imu_cfg.h"
#include "sensors.h"

#ifdef __cplusplus
extern "C" {
#endif

int icm42688_init(const IMUCommConfig *comm_cfg);
void icm42688_deinit(const IMUCommConfig *comm_cfg);
int icm42688_read_sample(const IMUCommConfig *comm_cfg,
                         ImuRawSample *sample);

#ifdef __cplusplus
}
#endif
