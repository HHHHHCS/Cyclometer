/* Focused GY-91 I2C bring-up probe.
 *
 * Board intent: GY-91 moves off SPI2 onto I2C1 with SDA=IO6, SCL=IO5 and
 * 7-bit address 0x68, freeing SPI2 for the TF card. This probe is read-only
 * with respect to storage and never initializes the TF card.
 *
 * It uses the BSP I2C driver to scan the configured IMU port, then goes
 * through the public imu_dev_* API and prints a few raw samples so WHO_AM_I,
 * accel/gyro data, optional barometer and optional on-chip auxiliary
 * magnetometer results are visible in one boot log. */

#include <cstdint>
#include <cstdio>
#include <initializer_list>

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" {
#include "drv_i2c.h"
#include "imu/gy91_comm.h"
#include "imu/imu_cfg.h"
}
#include "sensors.h"

namespace
{
void printLineState(const char *name, int pin)
{
    const gpio_num_t gpio = static_cast<gpio_num_t>(pin);
    gpio_reset_pin(gpio);
    gpio_set_direction(gpio, GPIO_MODE_INPUT);
    gpio_set_pull_mode(gpio, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(1000);
    const int with_pullup = gpio_get_level(gpio);
    gpio_set_pull_mode(gpio, GPIO_FLOATING);
    esp_rom_delay_us(1000);
    const int floating = gpio_get_level(gpio);
    gpio_set_pull_mode(gpio, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(1000);
    const int with_pulldown = gpio_get_level(gpio);
    gpio_set_pull_mode(gpio, GPIO_FLOATING);
    std::printf("i2c_line[%s IO%d]: floating=%d pullup=%d pulldown=%d\n", name, pin, floating,
                with_pullup, with_pulldown);
}

void scanPort(const struct I2CAttribute &attr)
{
    static const uint8_t kCandidates[] = {0x0C, 0x0D, 0x1E, 0x20, 0x48, 0x68, 0x69, 0x76, 0x77};
    std::printf("i2c_scan[port=%d SDA=IO%d SCL=IO%d speed=%u]:\n", static_cast<int>(attr.port_id),
                attr.port_cfg.sda_pin, attr.port_cfg.scl_pin,
                static_cast<unsigned>(attr.port_cfg.clk_speed_hz));
    std::fflush(stdout);

    for (size_t i = 0; i < sizeof(kCandidates) / sizeof(kCandidates[0]); ++i)
    {
        const uint8_t addr = kCandidates[i];
        const uint8_t reg = 0x75;
        uint8_t value = 0;
        const int ret = device_i2c_write_read(&attr, addr, &reg, 1, &value, 1);
        std::printf("i2c_scan[port=%d]: addr=0x%02X ret=%d read=0x%02X\n",
                    static_cast<int>(attr.port_id), addr, ret, value);
        std::fflush(stdout);
    }
}

struct BitbangI2c
{
    int sda;
    int scl;
    int half_us;
};

void bbI2cDelay(const BitbangI2c &bus)
{
    esp_rom_delay_us(bus.half_us);
}

void bbI2cInit(const BitbangI2c &bus)
{
    for (int pin : {bus.sda, bus.scl})
    {
        const gpio_num_t gpio = static_cast<gpio_num_t>(pin);
        gpio_reset_pin(gpio);
        gpio_set_level(gpio, 1);
        gpio_set_direction(gpio, GPIO_MODE_INPUT_OUTPUT_OD);
        gpio_set_pull_mode(gpio, GPIO_PULLUP_ONLY);
        gpio_set_level(gpio, 1);
    }
    bbI2cDelay(bus);
}

void bbI2cRelease(const BitbangI2c &bus)
{
    for (int pin : {bus.sda, bus.scl})
    {
        gpio_reset_pin(static_cast<gpio_num_t>(pin));
    }
}

void bbI2cStart(const BitbangI2c &bus)
{
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 1);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 1);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 0);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 0);
    bbI2cDelay(bus);
}

void bbI2cStop(const BitbangI2c &bus)
{
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 0);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 1);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 1);
    bbI2cDelay(bus);
}

bool bbI2cWriteByte(const BitbangI2c &bus, uint8_t value)
{
    for (int bit = 7; bit >= 0; --bit)
    {
        gpio_set_level(static_cast<gpio_num_t>(bus.sda), (value >> bit) & 1);
        bbI2cDelay(bus);
        gpio_set_level(static_cast<gpio_num_t>(bus.scl), 1);
        bbI2cDelay(bus);
        gpio_set_level(static_cast<gpio_num_t>(bus.scl), 0);
        bbI2cDelay(bus);
    }
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 1);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 1);
    bbI2cDelay(bus);
    const int ack = gpio_get_level(static_cast<gpio_num_t>(bus.sda));
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 0);
    bbI2cDelay(bus);
    return ack == 0;
}

uint8_t bbI2cReadByte(const BitbangI2c &bus, bool send_ack)
{
    uint8_t value = 0;
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 1);
    for (int bit = 0; bit < 8; ++bit)
    {
        bbI2cDelay(bus);
        gpio_set_level(static_cast<gpio_num_t>(bus.scl), 1);
        bbI2cDelay(bus);
        value = static_cast<uint8_t>((value << 1)
                                     | (gpio_get_level(static_cast<gpio_num_t>(bus.sda)) != 0 ? 1 : 0));
        gpio_set_level(static_cast<gpio_num_t>(bus.scl), 0);
        bbI2cDelay(bus);
    }
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), send_ack ? 0 : 1);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 1);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.scl), 0);
    bbI2cDelay(bus);
    gpio_set_level(static_cast<gpio_num_t>(bus.sda), 1);
    return value;
}

void bitbangI2cScan(int sda, int scl, int half_us)
{
    static const uint8_t kCandidates[] = {0x0C, 0x0D, 0x1E, 0x20, 0x48, 0x68, 0x69, 0x76, 0x77};
    const BitbangI2c bus = {sda, scl, half_us};
    std::printf("bitbang_i2c_scan[SDA=IO%d SCL=IO%d half_us=%d]:\n", sda, scl, half_us);
    bbI2cInit(bus);
    for (size_t i = 0; i < sizeof(kCandidates) / sizeof(kCandidates[0]); ++i)
    {
        const uint8_t addr = kCandidates[i];
        bbI2cStart(bus);
        const bool ack = bbI2cWriteByte(bus, static_cast<uint8_t>(addr << 1));
        bbI2cStop(bus);
        std::printf("bitbang_i2c_scan[half_us=%d]: addr=0x%02X write_ack=%d\n", half_us, addr,
                    ack ? 1 : 0);
        std::fflush(stdout);
    }

    /* If the IMU ACKs its write address, read WHO_AM_I (register 0x75). */
    bbI2cStart(bus);
    const bool addr_ack = bbI2cWriteByte(bus, static_cast<uint8_t>(0x68 << 1));
    bool reg_ack = false;
    bool read_ack = false;
    uint8_t who = 0;
    if (addr_ack)
    {
        reg_ack = bbI2cWriteByte(bus, 0x75);
        bbI2cStart(bus);
        read_ack = bbI2cWriteByte(bus, static_cast<uint8_t>((0x68 << 1) | 1));
        if (read_ack)
        {
            who = bbI2cReadByte(bus, false);
        }
    }
    bbI2cStop(bus);
    std::printf("bitbang_i2c_read[half_us=%d]: addr68_ack=%d reg_ack=%d read_ack=%d WHO_AM_I=0x%02X\n",
                half_us, addr_ack ? 1 : 0, reg_ack ? 1 : 0, read_ack ? 1 : 0, who);
    std::fflush(stdout);
    bbI2cRelease(bus);
}
}  // namespace

extern "C" void imuI2cBringupTestRun(void)
{
    std::printf("\n===== GY-91 I2C BRING-UP TEST =====\n");
    std::printf("storage: untouched (this probe does not initialize or access the TF card)\n");

    const IMUCommConfig *cfg = get_imu_comm_cfg_by_id(IMU_COMM_CFG_I2C);
    const IMUI2CAttribute_t *attr = get_imu_i2c_attr_by_id(IMU_I2C_ATTR_ID_DEFAULT);
    if (cfg == nullptr || attr == nullptr || cfg->type != IMU_COMM_TYPE_I2C)
    {
        std::printf("GY91_I2C_RESULT: pass=0 reason=missing_i2c_config\n");
        std::printf("===== GY-91 I2C TEST DONE =====\n");
        std::fflush(stdout);
        return;
    }

    std::printf("config: port=%d SDA=IO%d SCL=IO%d speed=%uHz addr=0x%02X\n",
                static_cast<int>(attr->port_id), attr->port_cfg.sda_pin, attr->port_cfg.scl_pin,
                static_cast<unsigned>(attr->port_cfg.clk_speed_hz), cfg->i2c_dev_addr);
    printLineState("SDA", attr->port_cfg.sda_pin);
    printLineState("SCL", attr->port_cfg.scl_pin);
    std::fflush(stdout);

    /* Independent open-drain bit-bang scan: separates a legacy-driver or
     * peripheral-clock issue from missing ACK/pull-up/wiring. */
    bitbangI2cScan(attr->port_cfg.sda_pin, attr->port_cfg.scl_pin, 5);
    bitbangI2cScan(attr->port_cfg.sda_pin, attr->port_cfg.scl_pin, 50);
    /* Diagnostic only: also try the opposite SDA/SCL assignment to rule out
     * a swapped pair of wires. The configured mapping stays SDA=IO6/SCL=IO5. */
    bitbangI2cScan(attr->port_cfg.scl_pin, attr->port_cfg.sda_pin, 5);
    bitbangI2cScan(attr->port_cfg.scl_pin, attr->port_cfg.sda_pin, 50);

    /* Raw BSP-bus scan first (one temporary reference), then release it so
     * the public device path initializes from a clean state. */
    const int bus_init_ret = device_i2c_init(attr);
    std::printf("device_i2c_init: ret=%d\n", bus_init_ret);
    std::fflush(stdout);
    if (bus_init_ret == 0 || bus_init_ret == 2)
    {
        scanPort(*attr);
        device_i2c_deinit(attr);
    }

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
            std::printf("imu_sample[%d]: ret=%d accel=(%.3f,%.3f,%.3f)m/s2 gyro=(%.3f,%.3f,%.3f)dps "
                        "temp=%.2fC pressure_valid=%u pressure=%.2fPa mag_reach=%u mag_valid=%u "
                        "mag_status=%d mag_raw=(%d,%d,%d)\n",
                        i, read_ret, sample.accel_mps2[0], sample.accel_mps2[1],
                        sample.accel_mps2[2], sample.gyro_dps[0], sample.gyro_dps[1],
                        sample.gyro_dps[2], sample.temperature_c, sample.pressure_valid,
                        sample.pressure_pa, sample.mag_reachable, sample.mag_valid,
                        sample.mag_status_code, sample.mag_raw[0], sample.mag_raw[1],
                        sample.mag_raw[2]);
            std::fflush(stdout);
            if (read_ret == 0)
            {
                ++valid_samples;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    const bool pass = (init_ret == 0) && (valid_samples == 8);
    std::printf("GY91_I2C_RESULT: pass=%d bus_init=%d imu_init=%d samples=%d/8\n",
                pass ? 1 : 0, bus_init_ret, init_ret, valid_samples);
    std::printf("===== GY-91 I2C TEST DONE =====\n");
    std::fflush(stdout);
}
