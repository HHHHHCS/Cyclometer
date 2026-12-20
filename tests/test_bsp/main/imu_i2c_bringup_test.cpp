/* Focused IMU I2C bring-up probe for the GY-91 socket.
 *
 * Board wiring: SDA=IO6, SCL=IO5, from the board configuration. The socket is
 * currently populated by an ICM-42688-P (WHO_AM_I=0x47), which only answers
 * I2C while the IO4 interface-select strap is high and uses IO7 (AP_AD0) to
 * pick address 0x68/0x69. imu_comm_prepare_i2c_straps() applies those two
 * levels; the generic IMU probe then dispatches by WHO_AM_I to either the
 * ICM-42688-P or the GY-91/MPU-9250 driver.
 *
 * The probe is read-only with respect to storage and never initializes or
 * accesses the TF card. */

#include <cstdint>
#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" {
#include "imu/gy91_comm.h"
#include "imu/imu_cfg.h"
}
#include "sensors.h"

extern "C" void imuI2cBringupTestRun(void)
{
    std::printf("\n===== GY-91 SOCKET I2C BRING-UP TEST =====\n");
    std::printf("storage: untouched (this probe does not initialize or access the TF card)\n");

    const IMUCommConfig *cfg = get_imu_comm_cfg_by_id(IMU_COMM_CFG_I2C);
    if (cfg == nullptr || cfg->i2c_attr == nullptr || cfg->type != IMU_COMM_TYPE_I2C)
    {
        std::printf("IMU_I2C_RESULT: pass=0 reason=missing_i2c_config\n");
        std::printf("===== IMU I2C TEST DONE =====\n");
        std::fflush(stdout);
        return;
    }

    const IMUI2CAttribute_t *attr = cfg->i2c_attr;
    std::printf("config: port=%d SDA=IO%d SCL=IO%d speed=%uHz addr=0x%02X "
                "iface_sel=IO%d(high) addr_sel=IO%d(low)\n",
                static_cast<int>(attr->port_id), attr->port_cfg.sda_pin, attr->port_cfg.scl_pin,
                static_cast<unsigned>(attr->port_cfg.clk_speed_hz), cfg->i2c_dev_addr,
                cfg->i2c_iface_sel_pin, cfg->i2c_addr_sel_pin);
    std::fflush(stdout);

    /* Raw WHO_AM_I read through the comm layer: this also exercises the strap
     * setup that runs before every I2C init. */
    const int bus_ret = gy91_comm_init(cfg);
    int raw_ret = -1;
    uint8_t who_am_i = 0;
    if (bus_ret == 0 || bus_ret == 2)
    {
        raw_ret = gy91_comm_read_regs(cfg, cfg->i2c_dev_addr, 0x75, &who_am_i, 1);
        gy91_comm_deinit(cfg);
    }
    const char *identity = "unknown";
    if (raw_ret == 0 && who_am_i == 0x47)
    {
        identity = "ICM-42688-P";
    }
    else if (raw_ret == 0 && (who_am_i == 0x71 || who_am_i == 0x73))
    {
        identity = "MPU-9250/MPU-9255";
    }
    std::printf("raw_probe: bus_init=%d who_ret=%d WHO_AM_I=0x%02X (%s)\n", bus_ret, raw_ret,
                who_am_i, identity);
    std::fflush(stdout);

    const int init_ret = imu_dev_init(IMU_DEV_0);
    std::printf("imu_dev_init: ret=%d\n", init_ret);
    std::fflush(stdout);

    int valid_samples = 0;
    if (init_ret == 0)
    {
        for (int i = 0; i < 8; ++i)
        {
            ImuRawSample sample = {};
            const int read_ret = imu_dev_read_sample(IMU_DEV_0, &sample);
            std::printf("imu_sample[%d]: ret=%d accel=(%.3f,%.3f,%.3f)m/s2 "
                        "gyro=(%.3f,%.3f,%.3f)dps temp=%.2fC pressure_valid=%u "
                        "mag_reachable=%u mag_valid=%u\n",
                        i, read_ret, sample.accel_mps2[0], sample.accel_mps2[1],
                        sample.accel_mps2[2], sample.gyro_dps[0], sample.gyro_dps[1],
                        sample.gyro_dps[2], sample.temperature_c, sample.pressure_valid,
                        sample.mag_reachable, sample.mag_valid);
            std::fflush(stdout);
            if (read_ret == 0)
            {
                ++valid_samples;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    const bool pass = (init_ret == 0) && (valid_samples == 8);
    std::printf("IMU_I2C_RESULT: pass=%d bus_init=%d who=0x%02X identity=%s imu_init=%d "
                "samples=%d/8\n",
                pass ? 1 : 0, bus_ret, who_am_i, identity, init_ret, valid_samples);
    std::printf("===== IMU I2C TEST DONE =====\n");
    std::fflush(stdout);
}
