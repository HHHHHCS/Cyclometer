#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int64_t platformTimeNowUs(void);
void platformDelayMs(uint32_t delay_ms);

#ifdef __cplusplus
}
#endif
