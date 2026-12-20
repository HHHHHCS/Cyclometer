#pragma once

#include <stdint.h>

#include "drv_i2c.h"

enum DisplayI2CAttributeID
{
    DISPLAY_I2C_ATTR_ID_0,
    DISPLAY_I2C_ATTR_ID_DEFAULT = DISPLAY_I2C_ATTR_ID_0,
    DISPLAY_I2C_ATTR_ID_MAX,
};

typedef struct I2CAttribute DisplayI2CAttribute_t;

enum DisplayPanelAttributeID
{
    DISPLAY_PANEL_ATTR_ID_0,
    DISPLAY_PANEL_ATTR_ID_DEFAULT = DISPLAY_PANEL_ATTR_ID_0,
    DISPLAY_PANEL_ATTR_ID_MAX,
};

typedef struct DisplayPanelAttribute
{
    int bl_pwm_pin;
} DisplayPanelAttribute_t;

enum DisplayXl9555AttributeID
{
    DISPLAY_XL9555_ATTR_ID_0,
    DISPLAY_XL9555_ATTR_ID_DEFAULT = DISPLAY_XL9555_ATTR_ID_0,
    DISPLAY_XL9555_ATTR_ID_MAX,
};

/* New-board XL9555 port-0 map. The LCD reset is display-owned and now lives
 * on P06; port0_config is the shared port-0 direction word (1 = input) owned
 * by the key-input driver, used here to prove the display's own direction bit
 * does not collide with a key pin. */
typedef struct DisplayXl9555Attribute
{
    uint16_t lcd_reset_mask;
    uint16_t port0_config;
} DisplayXl9555Attribute_t;

const DisplayI2CAttribute_t *get_display_i2c_attr_by_id(
    enum DisplayI2CAttributeID idx);
const DisplayPanelAttribute_t *get_display_panel_attr_by_id(
    enum DisplayPanelAttributeID idx);
const DisplayXl9555Attribute_t *get_display_xl9555_attr_by_id(
    enum DisplayXl9555AttributeID idx);
uint8_t get_display_i2c_default_dev_addr(void);
int get_display_lcd_bl_pwm_pin(void);
