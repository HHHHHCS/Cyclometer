#pragma once

/* New-board buzzer PWM line (IO18) recorded as board configuration only.
 * No LEDC/PWM driver is initialized here and no frequency/duty is known
 * yet, so only the wiring fact is encoded. */
enum BuzzerAttributeID
{
    BUZZER_ATTR_ID_0,
    BUZZER_ATTR_ID_DEFAULT = BUZZER_ATTR_ID_0,
    BUZZER_ATTR_ID_MAX,
};

typedef struct BuzzerAttribute
{
    int pwm_pin;
} BuzzerAttribute_t;

const BuzzerAttribute_t *get_buzzer_attr_by_id(enum BuzzerAttributeID idx);
