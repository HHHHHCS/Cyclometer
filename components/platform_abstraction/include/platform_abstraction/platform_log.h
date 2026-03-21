#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void platformLogError(const char *tag, const char *format, ...);
void platformLogWarn(const char *tag, const char *format, ...);
void platformLogInfo(const char *tag, const char *format, ...);
void platformLogDebug(const char *tag, const char *format, ...);

#ifdef __cplusplus
}
#endif

#define PLATFORM_LOGE(tag, format, ...) platformLogError((tag), (format), ##__VA_ARGS__)
#define PLATFORM_LOGW(tag, format, ...) platformLogWarn((tag), (format), ##__VA_ARGS__)
#define PLATFORM_LOGI(tag, format, ...) platformLogInfo((tag), (format), ##__VA_ARGS__)
#define PLATFORM_LOGD(tag, format, ...) platformLogDebug((tag), (format), ##__VA_ARGS__)
