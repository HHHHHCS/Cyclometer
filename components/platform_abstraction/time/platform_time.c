#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "platform_abstraction/platform_time.h"

int64_t platformTimeNowUs(void)
{
    return esp_timer_get_time();
}

void platformDelayMs(const uint32_t delay_ms)
{
    vTaskDelay(pdMS_TO_TICKS(delay_ms));
}
