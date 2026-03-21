#pragma once

#include <stdint.h>

#include "imu/imu_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

int gy91_comm_init(const IMUCommConfig *comm_cfg);
void gy91_comm_deinit(const IMUCommConfig *comm_cfg);

int gy91_comm_read_regs(const IMUCommConfig *comm_cfg,
                        uint8_t dev_addr,
                        uint8_t reg,
                        uint8_t *buffer,
                        uint32_t buffer_size);

int gy91_comm_write_regs(const IMUCommConfig *comm_cfg,
                         uint8_t dev_addr,
                         uint8_t reg,
                         const uint8_t *buffer,
                         uint32_t buffer_size);

#ifdef __cplusplus
}
#endif
