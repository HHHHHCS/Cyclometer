#pragma once

#include "sensors.h"

#ifdef __cplusplus
extern "C" {
#endif

int imu_default_init(void);
void imu_default_deinit(void);
int imu_default_read_sample(ImuRawSample *sample);

#ifdef __cplusplus
}
#endif
