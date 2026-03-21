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

const DisplayI2CAttribute_t *get_display_i2c_attr_by_id(
    enum DisplayI2CAttributeID idx);
uint8_t get_display_i2c_default_dev_addr(void);
