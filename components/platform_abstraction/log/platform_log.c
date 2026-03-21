#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"

#include "platform_abstraction/platform_log.h"

enum
{
    PLATFORM_LOG_BUFFER_SIZE = 256,
};

static void platformLogWrite(const esp_log_level_t level,
                             const char *tag,
                             const char *format,
                             va_list args)
{
    char message[PLATFORM_LOG_BUFFER_SIZE] = {0};
    size_t length;

    (void)vsnprintf(message, sizeof(message), format, args);

    length = strnlen(message, sizeof(message));
    if (length == 0 || message[length - 1] != '\n')
    {
        if (length + 1 < sizeof(message))
        {
            message[length] = '\n';
            message[length + 1] = '\0';
        }
        else
        {
            message[sizeof(message) - 2] = '\n';
            message[sizeof(message) - 1] = '\0';
        }
    }

    esp_log_write(level, tag, "%s", message);
}

void platformLogError(const char *tag, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    platformLogWrite(ESP_LOG_ERROR, tag, format, args);
    va_end(args);
}

void platformLogWarn(const char *tag, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    platformLogWrite(ESP_LOG_WARN, tag, format, args);
    va_end(args);
}

void platformLogInfo(const char *tag, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    platformLogWrite(ESP_LOG_INFO, tag, format, args);
    va_end(args);
}

void platformLogDebug(const char *tag, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    platformLogWrite(ESP_LOG_DEBUG, tag, format, args);
    va_end(args);
}
