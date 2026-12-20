#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Reusable buzzer driver on the board PWM pin.
 *
 * The GPIO comes from get_buzzer_attr_by_id(BUZZER_ATTR_ID_DEFAULT)->pwm_pin
 * (devices/buzzer/buzzer_cfg.c), never from a hard-coded pin here. The output
 * is driven by one LEDC channel/timer: buzzerSetTone() sets pitch and duty for
 * a PWM tone, buzzerOn()/buzzerOff() gate the same channel, and buzzerBeep()
 * is a bounded blocking beep that always leaves the output silent. */

enum BuzzerStatus
{
    BUZZER_OK = 0,
    BUZZER_ERR_INVALID_ARG = 1,
    BUZZER_ERR_CONFIG_MISSING = 2,
    BUZZER_ERR_TIMER = 3,
    BUZZER_ERR_CHANNEL = 4,
    BUZZER_ERR_NOT_INITIALIZED = 5,
    BUZZER_ERR_APPLY = 6,
};

/* Lazily configures the LEDC timer/channel for the configured pin. Idempotent:
 * a second call returns BUZZER_OK while already ready. Best-effort and
 * non-fatal: a configuration failure is recorded and the mapped status is
 * returned, and a later call retries the bring-up. */
int buzzerInit(void);

/* Releases the LEDC channel and timer and silences the pin. Safe to call
 * before init. */
void buzzerDeinit(void);

/* Returns 1 when the LEDC timer/channel are configured, otherwise 0. */
int buzzerIsReady(void);

/* Drives the pin steadily at the current tone (default ~2700 Hz, 50% duty
 * until buzzerSetTone() changes it). */
int buzzerOn(void);

/* Silences the output but keeps the LEDC timer/channel initialized. */
int buzzerOff(void);

/* Sets the PWM tone. Validates freq_hz > 0 and 0 <= duty_percent <= 100 and
 * applies the new frequency and duty to the running channel. */
int buzzerSetTone(int freq_hz, int duty_percent);

/* Applies the tone, blocks for duration_ms, then silences the output. Returns
 * after the pin is off. */
int buzzerBeep(int freq_hz, int duty_percent, int duration_ms);

#ifdef __cplusplus
}
#endif
