#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "platform_abstraction/platform_sync.h"

static SemaphoreHandle_t g_platform_global_locks[PLATFORM_GLOBAL_LOCK_MAX] = {0};
static StaticSemaphore_t g_platform_global_lock_buffers[PLATFORM_GLOBAL_LOCK_MAX] = {0};
static portMUX_TYPE g_platform_global_lock_guard = portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t platformGetGlobalLockHandle(const enum PlatformGlobalLockId lock_id)
{
    SemaphoreHandle_t handle = NULL;

    if (lock_id < 0 || lock_id >= PLATFORM_GLOBAL_LOCK_MAX)
    {
        return NULL;
    }

    portENTER_CRITICAL(&g_platform_global_lock_guard);
    if (g_platform_global_locks[lock_id] == NULL)
    {
        g_platform_global_locks[lock_id] = xSemaphoreCreateMutexStatic(
            &g_platform_global_lock_buffers[lock_id]);
    }

    handle = g_platform_global_locks[lock_id];
    portEXIT_CRITICAL(&g_platform_global_lock_guard);

    return handle;
}

int platformGlobalLock(const enum PlatformGlobalLockId lock_id, const uint32_t timeout_ms)
{
    const TickType_t timeout_ticks = (timeout_ms == PLATFORM_LOCK_WAIT_FOREVER)
        ? portMAX_DELAY
        : pdMS_TO_TICKS(timeout_ms);

    SemaphoreHandle_t handle = platformGetGlobalLockHandle(lock_id);
    if (handle == NULL)
    {
        return 1;
    }

    return xSemaphoreTake(handle, timeout_ticks) == pdTRUE ? 0 : 2;
}

int platformGlobalUnlock(const enum PlatformGlobalLockId lock_id)
{
    SemaphoreHandle_t handle = platformGetGlobalLockHandle(lock_id);
    if (handle == NULL)
    {
        return 1;
    }

    return xSemaphoreGive(handle) == pdTRUE ? 0 : 2;
}
