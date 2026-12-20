#include <stddef.h>

#include "mag/default.h"
#include "mag/mag_cfg.h"

#include "drv_i2c.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("mag_default")
#endif

enum
{
    /* AK09918 register map, AK09918/AK09911 family: reg 0x00 = WIA
     * (Who-am-I), reg 0x01 = company/device ID. The raw values are logged at
     * bring-up; the expected identity values are NOT asserted as fact because
     * no authoritative source exists in-repo (未证实). */
    MAG_REG_WIA = 0x00,
    MAG_REG_COMPANY_ID = 0x01,
};

/* Measurement registers of the same AK09918/AK8963 family map: ST1 = status 1
 * (data-ready), HXL..HZH = little-endian X/Y/Z counts, ST2 = status 2 (reports
 * magnetic overflow and must be read after the data registers to release the
 * measurement), CNTL2 = measurement mode. */
enum
{
    MAG_REG_ST1 = 0x10,
    MAG_REG_HXL = 0x11,
    MAG_REG_HZH = 0x16,
    MAG_REG_ST2 = 0x18,
    MAG_REG_CNTL2 = 0x31,
};

enum
{
    /* ST1 bit0 is the data-ready flag. The magnetic-overflow flag HOFL is NOT
     * in ST1 on this family; it is bit3 of ST2 (AK09912_REG_ST2_HOFL_MASK in
     * the Linux ak8975 driver). */
    MAG_ST1_DRDY = 0x01,
    /* ST2 bits: HOFL (bit3) reports magnetic overflow of the frame that was
     * just read out. */
    MAG_ST2_HOFL = 0x08,
    /* CNTL2 single-measurement mode; the part returns to power-down after the
     * measurement is read out through ST2. */
    MAG_MODE_SINGLE = 0x01,
    MAG_DATA_REG_COUNT = (MAG_REG_HZH - MAG_REG_HXL + 1),
    MAG_DRDY_RETRY_COUNT = 30,
    MAG_DRDY_RETRY_DELAY_MS = 2,
};

/* AK09918 sensitivity: 0.15 uT per LSB of the 16-bit output. */
#define MAG_MICROTESLA_PER_LSB (0.15f)

struct MagState
{
    uint8_t initialized;
    uint8_t addr_7bit;
    uint8_t wia;
    uint8_t company_id;
    uint8_t company_id_valid;
};

static struct MagState g_mag_state = {0};

/* Read `value_count` registers starting at `reg` in one transaction. A
 * register read only succeeds when the slave ACKs both the write (register)
 * and read phases, so a NACK/absent device returns non-zero. */
static int magReadRegisters(const struct I2CAttribute *i2c_attr,
                            const uint8_t addr_7bit,
                            const uint8_t reg,
                            uint8_t *values,
                            const uint32_t value_count)
{
    if (values == NULL || value_count == 0U)
    {
        return 1;
    }

    if (device_i2c_write_read(i2c_attr, addr_7bit, &reg, 1,
                              values, value_count) != 0)
    {
        return 1;
    }

    return 0;
}

/* Probe/read one register. A register read only succeeds when the slave ACKs
 * both the write (register) and read phases, so a NACK/absent device returns
 * non-zero. */
static int magReadRegister(const struct I2CAttribute *i2c_attr,
                           const uint8_t addr_7bit,
                           const uint8_t reg,
                           uint8_t *value)
{
    return magReadRegisters(i2c_attr, addr_7bit, reg, value, 1);
}

static int magWriteRegister(const struct I2CAttribute *i2c_attr,
                            const uint8_t addr_7bit,
                            const uint8_t reg,
                            const uint8_t value)
{
    const uint8_t payload[2] = {reg, value};

    if (device_i2c_write(i2c_attr, addr_7bit, payload,
                         (uint32_t)sizeof(payload)) != 0)
    {
        return 1;
    }

    return 0;
}

int mag_default_init(void)
{
    const MagAttribute_t *attr = get_mag_attr_by_id(MAG_ATTR_ID_DEFAULT);
    const uint8_t *probe_addr_list;
    uint32_t probe_addr_count;
    uint32_t probe_idx;
    uint8_t chosen_addr = 0;
    uint8_t wia = 0;
    uint8_t company_id = 0;
    int have_company_id = 0;
    int i2c_ret;

    if (g_mag_state.initialized != 0U)
    {
        return 0;
    }

    if (attr == NULL)
    {
        PLATFORM_LOGE(LOG_TAG, "Magnetometer config is unavailable.");
        return 1;
    }

    /* device_i2c_init returns 0 for a fresh bus and 2 when this config reuses
     * an already-initialized bus; both mean the bus is usable. */
    i2c_ret = device_i2c_init(&attr->i2c_attr);
    if (i2c_ret != 0 && i2c_ret != 2)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "AK09918 i2c init failed, port=%d scl=%d sda=%d ret=%d.",
                      (int)attr->i2c_attr.port_id,
                      attr->i2c_attr.port_cfg.scl_pin,
                      attr->i2c_attr.port_cfg.sda_pin,
                      i2c_ret);
        return 1;
    }

    probe_addr_list = get_mag_probe_addr_list();
    probe_addr_count = get_mag_probe_addr_count();

    for (probe_idx = 0; probe_idx < probe_addr_count; ++probe_idx)
    {
        const uint8_t candidate = probe_addr_list[probe_idx];
        uint8_t candidate_wia = 0;

        if (candidate > 0x7FU)
        {
            continue;
        }

        if (magReadRegister(&attr->i2c_attr, candidate, MAG_REG_WIA,
                            &candidate_wia) == 0)
        {
            chosen_addr = candidate;
            wia = candidate_wia;
            break;
        }
    }

    if (chosen_addr == 0U)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "AK09918 not found port=%d scl=%d sda=%d probed=%u addr(s); "
                      "check strap, pull-ups and IO9/IO10 wiring.",
                      (int)attr->i2c_attr.port_id,
                      attr->i2c_attr.port_cfg.scl_pin,
                      attr->i2c_attr.port_cfg.sda_pin,
                      (unsigned)probe_addr_count);
        device_i2c_deinit(&attr->i2c_attr);
        return 1;
    }

    have_company_id =
        (magReadRegister(&attr->i2c_attr, chosen_addr, MAG_REG_COMPANY_ID,
                         &company_id) == 0) ? 1 : 0;

    g_mag_state.initialized = 1;
    g_mag_state.addr_7bit = chosen_addr;
    g_mag_state.wia = wia;
    g_mag_state.company_id = company_id;
    g_mag_state.company_id_valid = (uint8_t)have_company_id;

    /* Single one-shot bring-up line: enough to diagnose the bus from a serial
     * log alone. No per-poll logging follows this. The WHO_AM_I / company-ID
     * register values are raw reads; the datasheet-expected identity is not
     * asserted here (未证实). */
    PLATFORM_LOGI(LOG_TAG,
                  "AK09918 ready port=%d scl=%d sda=%d addr=0x%02X wia=0x%02X company_id=0x%02X (company_unreadable=%d, expected values 未证实)",
                  (int)attr->i2c_attr.port_id,
                  attr->i2c_attr.port_cfg.scl_pin,
                  attr->i2c_attr.port_cfg.sda_pin,
                  (unsigned)chosen_addr,
                  (unsigned)wia,
                  (unsigned)company_id,
                  have_company_id != 0 ? 0 : 1);

    return 0;
}

void mag_default_deinit(void)
{
    const MagAttribute_t *attr;

    if (g_mag_state.initialized == 0U)
    {
        return;
    }

    attr = get_mag_attr_by_id(MAG_ATTR_ID_DEFAULT);
    if (attr != NULL)
    {
        device_i2c_deinit(&attr->i2c_attr);
    }

    g_mag_state = (struct MagState){0};
    PLATFORM_LOGI(LOG_TAG, "AK09918 deinitialized.");
}

int mag_default_is_ready(void)
{
    return g_mag_state.initialized != 0U ? 1 : 0;
}

uint8_t mag_default_get_addr_7bit(void)
{
    return g_mag_state.addr_7bit;
}

int mag_default_read_sample(MagRawSample *sample)
{
    const MagAttribute_t *attr;
    uint8_t st1 = 0;
    uint8_t data_raw[MAG_DATA_REG_COUNT] = {0};
    uint8_t st2 = 0;
    uint8_t drdy_seen = 0;
    uint32_t retry;
    uint32_t axis;
    int result = 0;

    if (sample == NULL)
    {
        return 1;
    }

    sample->raw[0] = 0;
    sample->raw[1] = 0;
    sample->raw[2] = 0;
    sample->microtesla[0] = 0.0f;
    sample->microtesla[1] = 0.0f;
    sample->microtesla[2] = 0.0f;
    sample->drdy = 0;
    sample->overflow = 0;
    sample->valid = 0;
    sample->st2 = 0;

    if (g_mag_state.initialized == 0U)
    {
        return 1;
    }

    attr = get_mag_attr_by_id(MAG_ATTR_ID_DEFAULT);
    if (attr == NULL)
    {
        return 1;
    }

    /* Trigger one single-measurement conversion. An absent device NACKs here
     * and the call returns immediately instead of blocking on a later step. */
    if (magWriteRegister(&attr->i2c_attr, g_mag_state.addr_7bit,
                         MAG_REG_CNTL2, MAG_MODE_SINGLE) != 0)
    {
        return 2;
    }

    /* Poll ST1 for DRDY with a bounded retry budget: the part needs about
     * 9 ms per single measurement at 10 Hz mode resolution, so ~30 retries x
     * 2 ms = ~60 ms covers a normal conversion with margin. The budget stays
     * strictly bounded and sleeps through platformDelayMs, never a busy-wait. */
    for (retry = 0; retry <= (uint32_t)MAG_DRDY_RETRY_COUNT; ++retry)
    {
        if (magReadRegister(&attr->i2c_attr, g_mag_state.addr_7bit,
                            MAG_REG_ST1, &st1) != 0)
        {
            result = 3;
            break;
        }

        if ((st1 & (uint8_t)MAG_ST1_DRDY) != 0U)
        {
            drdy_seen = 1;
            break;
        }

        if (retry < (uint32_t)MAG_DRDY_RETRY_COUNT)
        {
            platformDelayMs((uint32_t)MAG_DRDY_RETRY_DELAY_MS);
        }
    }

    /* Observation flags are truthful rather than constant: drdy is 1 only when
     * a DRDY was actually seen while polling, and overflow is the HOFL bit of
     * the ST2 byte of the frame that was read out. */
    sample->drdy = drdy_seen;
    if (result == 0 && drdy_seen == 0U)
    {
        result = 4;
    }

    if (result == 0
        && magReadRegisters(&attr->i2c_attr, g_mag_state.addr_7bit,
                            MAG_REG_HXL, data_raw,
                            (uint32_t)MAG_DATA_REG_COUNT) != 0)
    {
        result = 5;
    }

    /* ST2 must be read after the data registers to release the measurement, so
     * a DRDY-timeout exit (ret 3/4/5) must still read it: leaving the lock
     * unreleased lets the stale DRDY make the next 1 Hz read return the
     * previous conversion. One bounded, non-blocking transaction on every exit
     * after a successful trigger; a failed read leaves sample->st2 at 0 and
     * does not change the return code. */
    if (magReadRegister(&attr->i2c_attr, g_mag_state.addr_7bit,
                        MAG_REG_ST2, &st2) == 0)
    {
        sample->st2 = st2;
    }

    if (result != 0)
    {
        return result;
    }

    sample->overflow = ((st2 & (uint8_t)MAG_ST2_HOFL) != 0U) ? 1U : 0U;

    for (axis = 0; axis < 3U; ++axis)
    {
        const int16_t counts =
            (int16_t)(((uint16_t)data_raw[axis * 2U + 1U] << 8)
                      | (uint16_t)data_raw[axis * 2U]);

        sample->raw[axis] = counts;
        sample->microtesla[axis] = (float)counts * MAG_MICROTESLA_PER_LSB;
    }

    sample->valid = (sample->overflow == 0U) ? 1U : 0U;

    return sample->valid != 0U ? 0 : 6;
}
