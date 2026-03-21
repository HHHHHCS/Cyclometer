#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum PlatformGlobalLockId
{
    PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER = 0,
    PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER,
    PLATFORM_GLOBAL_LOCK_MAX,
};

enum
{
    PLATFORM_LOCK_WAIT_FOREVER = 0xFFFFFFFFu,
};

int platformGlobalLock(enum PlatformGlobalLockId lock_id, uint32_t timeout_ms);
int platformGlobalUnlock(enum PlatformGlobalLockId lock_id);

#ifdef __cplusplus
}
#endif
