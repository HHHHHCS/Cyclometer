#include <stddef.h>
#include <stdint.h>

#include "driver/ledc.h"
#include "esp_err.h"

#include "buzzer/buzzer.h"
#include "buzzer/buzzer_cfg.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("buzzer")
#endif

#define BUZZER_DEFAULT_FREQ_HZ (2700)
#define BUZZER_DEFAULT_DUTY_PERCENT (50)
#define BUZZER_DUTY_RESOLUTION (LEDC_TIMER_10_BIT)
#define BUZZER_DUTY_MAX ((1u << 10) - 1u)

struct BuzzerState
{
    uint8_t ready;

    int pin;
    int freq_hz;
    int duty_percent;

    ledc_mode_t speed_mode;
    ledc_timer_t timer;
    ledc_channel_t channel;
};

static struct BuzzerState g_buzzer_state = {
    .pin = -1,
    .freq_hz = BUZZER_DEFAULT_FREQ_HZ,
    .duty_percent = BUZZER_DEFAULT_DUTY_PERCENT,
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .timer = LEDC_TIMER_0,
    .channel = LEDC_CHANNEL_0,
};

static uint32_t buzzerDutyFromPercent(const int duty_percent)
{
    return (uint32_t)(((int64_t)duty_percent * (int64_t)BUZZER_DUTY_MAX) / 100);
}

static int buzzerApplyTone(const int freq_hz, const int duty_percent)
{
    esp_err_t err;
    const uint32_t duty = buzzerDutyFromPercent(duty_percent);

    err = ledc_set_freq(g_buzzer_state.speed_mode, g_buzzer_state.timer, (uint32_t)freq_hz);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to set tone frequency %d Hz, err=0x%x.",
                      freq_hz, (unsigned int)err);
        return BUZZER_ERR_APPLY;
    }

    err = ledc_set_duty(g_buzzer_state.speed_mode, g_buzzer_state.channel, duty);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to set tone duty %d%%, err=0x%x.",
                      duty_percent, (unsigned int)err);
        return BUZZER_ERR_APPLY;
    }

    err = ledc_update_duty(g_buzzer_state.speed_mode, g_buzzer_state.channel);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to apply tone duty %d%%, err=0x%x.",
                      duty_percent, (unsigned int)err);
        return BUZZER_ERR_APPLY;
    }

    return BUZZER_OK;
}

int buzzerInit(void)
{
    const BuzzerAttribute_t *attr;
    ledc_timer_config_t timer_config;
    ledc_channel_config_t channel_config;
    esp_err_t err;

    if (g_buzzer_state.ready)
    {
        return BUZZER_OK;
    }

    attr = get_buzzer_attr_by_id(BUZZER_ATTR_ID_DEFAULT);
    if (attr == NULL)
    {
        PLATFORM_LOGE(LOG_TAG, "Buzzer config is missing.");
        return BUZZER_ERR_CONFIG_MISSING;
    }

    if (attr->pwm_pin < 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Buzzer pin %d is not usable.", attr->pwm_pin);
        return BUZZER_ERR_CONFIG_MISSING;
    }

    g_buzzer_state.pin = attr->pwm_pin;

    timer_config.speed_mode = g_buzzer_state.speed_mode;
    timer_config.duty_resolution = BUZZER_DUTY_RESOLUTION;
    timer_config.timer_num = g_buzzer_state.timer;
    timer_config.freq_hz = (uint32_t)g_buzzer_state.freq_hz;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    timer_config.deconfigure = false;

    err = ledc_timer_config(&timer_config);
    if (err != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to configure LEDC timer, err=0x%x.", (unsigned int)err);
        return BUZZER_ERR_TIMER;
    }

    channel_config.gpio_num = g_buzzer_state.pin;
    channel_config.speed_mode = g_buzzer_state.speed_mode;
    channel_config.channel = g_buzzer_state.channel;
    channel_config.timer_sel = g_buzzer_state.timer;
    channel_config.duty = 0;
    channel_config.hpoint = 0;
    channel_config.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    channel_config.flags.output_invert = 0;

    err = ledc_channel_config(&channel_config);
    if (err != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to configure LEDC channel on pin IO%d, err=0x%x.",
                      g_buzzer_state.pin, (unsigned int)err);

        /* The timer is already configured here, so release it as well to avoid
         * leaving an orphaned timer behind on this failure path. */
        err = ledc_timer_pause(g_buzzer_state.speed_mode, g_buzzer_state.timer);
        if (err != ESP_OK)
        {
            PLATFORM_LOGW(LOG_TAG, "Failed to pause LEDC timer after channel failure, err=0x%x.",
                          (unsigned int)err);
        }

        timer_config.speed_mode = g_buzzer_state.speed_mode;
        timer_config.duty_resolution = BUZZER_DUTY_RESOLUTION;
        timer_config.timer_num = g_buzzer_state.timer;
        timer_config.freq_hz = 0;
        timer_config.clk_cfg = LEDC_AUTO_CLK;
        timer_config.deconfigure = true;
        err = ledc_timer_config(&timer_config);
        if (err != ESP_OK)
        {
            PLATFORM_LOGW(LOG_TAG, "Failed to release LEDC timer after channel failure, err=0x%x.",
                          (unsigned int)err);
        }

        return BUZZER_ERR_CHANNEL;
    }

    /* The channel is configured with duty 0, so the pin stays silent until
     * buzzerOn()/buzzerSetTone()/buzzerBeep() explicitly drive it. */
    g_buzzer_state.ready = 1;
    PLATFORM_LOGI(LOG_TAG, "Buzzer ready: pin=IO%d freq=%d Hz duty=%d%%.",
                  g_buzzer_state.pin,
                  g_buzzer_state.freq_hz,
                  g_buzzer_state.duty_percent);
    return BUZZER_OK;
}

void buzzerDeinit(void)
{
    ledc_timer_config_t timer_config;
    esp_err_t err;

    if (g_buzzer_state.ready)
    {
        err = ledc_stop(g_buzzer_state.speed_mode, g_buzzer_state.channel, 0);
        if (err != ESP_OK)
        {
            PLATFORM_LOGW(LOG_TAG, "Failed to stop LEDC channel, err=0x%x.", (unsigned int)err);
        }

        err = ledc_timer_pause(g_buzzer_state.speed_mode, g_buzzer_state.timer);
        if (err != ESP_OK)
        {
            PLATFORM_LOGW(LOG_TAG, "Failed to pause LEDC timer, err=0x%x.", (unsigned int)err);
        }

        timer_config.speed_mode = g_buzzer_state.speed_mode;
        timer_config.duty_resolution = BUZZER_DUTY_RESOLUTION;
        timer_config.timer_num = g_buzzer_state.timer;
        timer_config.freq_hz = 0;
        timer_config.clk_cfg = LEDC_AUTO_CLK;
        timer_config.deconfigure = true;
        err = ledc_timer_config(&timer_config);
        if (err != ESP_OK)
        {
            PLATFORM_LOGW(LOG_TAG, "Failed to release LEDC timer, err=0x%x.", (unsigned int)err);
        }
    }

    g_buzzer_state.ready = 0;
    PLATFORM_LOGI(LOG_TAG, "Buzzer deinitialized.");
}

int buzzerIsReady(void)
{
    return g_buzzer_state.ready ? 1 : 0;
}

int buzzerOn(void)
{
    int ret;

    if (!g_buzzer_state.ready)
    {
        return BUZZER_ERR_NOT_INITIALIZED;
    }

    ret = buzzerApplyTone(g_buzzer_state.freq_hz, g_buzzer_state.duty_percent);
    if (ret != BUZZER_OK)
    {
        return ret;
    }

    PLATFORM_LOGI(LOG_TAG, "Buzzer on: freq=%d Hz duty=%d%%.",
                  g_buzzer_state.freq_hz,
                  g_buzzer_state.duty_percent);
    return BUZZER_OK;
}

int buzzerOff(void)
{
    esp_err_t err;

    if (!g_buzzer_state.ready)
    {
        return BUZZER_ERR_NOT_INITIALIZED;
    }

    err = ledc_set_duty(g_buzzer_state.speed_mode, g_buzzer_state.channel, 0);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to set idle duty, err=0x%x.", (unsigned int)err);
        return BUZZER_ERR_APPLY;
    }

    err = ledc_update_duty(g_buzzer_state.speed_mode, g_buzzer_state.channel);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to apply idle duty, err=0x%x.", (unsigned int)err);
        return BUZZER_ERR_APPLY;
    }

    PLATFORM_LOGI(LOG_TAG, "Buzzer off.");
    return BUZZER_OK;
}

int buzzerSetTone(const int freq_hz, const int duty_percent)
{
    int ret;

    if (freq_hz <= 0 || duty_percent < 0 || duty_percent > 100)
    {
        return BUZZER_ERR_INVALID_ARG;
    }

    if (!g_buzzer_state.ready)
    {
        return BUZZER_ERR_NOT_INITIALIZED;
    }

    ret = buzzerApplyTone(freq_hz, duty_percent);
    if (ret != BUZZER_OK)
    {
        return ret;
    }

    g_buzzer_state.freq_hz = freq_hz;
    g_buzzer_state.duty_percent = duty_percent;
    return BUZZER_OK;
}

/* Forces the channel to duty 0 directly, bypassing the normal off path, so the
 * output cannot be left sounding if buzzerOff() failed to apply. */
static void buzzerForceSilence(void)
{
    esp_err_t err;
    int attempt;

    for (attempt = 0; attempt < 2; attempt++)
    {
        err = ledc_set_duty(g_buzzer_state.speed_mode, g_buzzer_state.channel, 0);
        if (err == ESP_OK)
        {
            err = ledc_update_duty(g_buzzer_state.speed_mode, g_buzzer_state.channel);
        }

        if (err == ESP_OK)
        {
            return;
        }
    }

    PLATFORM_LOGE(LOG_TAG, "Failed to force buzzer silent, err=0x%x.", (unsigned int)err);
}

int buzzerBeep(const int freq_hz, const int duty_percent, const int duration_ms)
{
    int ret;

    if (freq_hz <= 0 || duty_percent < 0 || duty_percent > 100 || duration_ms <= 0)
    {
        return BUZZER_ERR_INVALID_ARG;
    }

    if (!g_buzzer_state.ready)
    {
        return BUZZER_ERR_NOT_INITIALIZED;
    }

    ret = buzzerSetTone(freq_hz, duty_percent);
    if (ret != BUZZER_OK)
    {
        return ret;
    }

    platformDelayMs((uint32_t)duration_ms);

    ret = buzzerOff();
    if (ret != BUZZER_OK)
    {
        buzzerForceSilence();
    }

    return ret;
}
