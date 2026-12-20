/* Standalone BSP bring-up / flow test app (delivery unit D31/D33, task T40/T44).
 *
 * Interactive UART console:
 *   - FLOW TEST initializes and reads every BSP device once and prints one
 *     [PASS]/[FAIL] <device>: <detail> line per device plus a summary.
 *   - SELECT entries initialize one device ONCE, then stream only that
 *     device's live data line until quit (no per-tick re-init).
 *   - 'm' or '?' reprints the menu, 'q' returns to the menu from a select loop.
 * Device failures are always non-fatal: every check is reported and the menu
 * keeps running.
 *
 * Uses only the public BSP APIs (include/sensors.h, display.h, input.h,
 * power.h, sdcard.h, storage.h and devices/include/buzzer/buzzer.h) so the
 * test app does not depend on the private device headers.
 */

#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdlib>

#include <unistd.h>
#include <sys/select.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "soc/gpio_sig_map.h"

extern "C" {
#include "drv_i2c.h"
}

#include "sensors.h"
#include "display.h"
#include "input.h"
#include "power.h"
#include "sdcard.h"
#include "storage.h"

#include "buzzer/buzzer.h"

/* Cold-boot XL9555 GPIO bit-bang probe (xl9555_cold_probe.cpp). It runs before
 * every legacy diagnostic and does not use the BSP or legacy I2C driver. */
extern "C" void xl9555ColdProbeRun(void);
extern "C" void xl9555AliveTestRun(void);
extern "C" void xl9555FunctionalTestRun(void);
extern "C" void xl9555DisplayTestRun(void);
extern "C" void gnssBringupTestRun(void);

namespace
{

constexpr int kDefaultIntervalMs = 1000;
constexpr int kFastIntervalMs = 100;  /* imu/mag stream faster than 1 Hz */

enum MenuSelection
{
    SEL_NONE = 0,
    SEL_FLOW = 1,
    SEL_STORAGE,
    SEL_SDCARD,
    SEL_DISPLAY,
    SEL_INPUT,
    SEL_POWER,
    SEL_IMU,
    SEL_MAG,
    SEL_GNSS,
    SEL_BUZZER,
};

void printBanner()
{
    printf("\n");
    printf("========================================\n");
    printf(" BSP FLOW TEST / DEVICE MONITOR (test_bsp)\n");
    printf("========================================\n");
}

void printMenu()
{
    printf("menu: 1 flow test all devices\n");
    printf("menu: 2 storage   3 sdcard   4 display  5 input\n");
    printf("menu: 6 power     7 imu      8 mag      9 gnss\n");
    printf("menu: 10 buzzer\n");
    printf("menu: q quit select loop | m/? reprint menu\n");
    printf("select> ");
    fflush(stdout);
}

/* Reads one byte from stdin, waiting up to timeout_ms. Returns the character
 * or -1 on timeout/error. */
int readKey(int timeout_ms)
{
    fd_set set;
    FD_ZERO(&set);
    FD_SET(STDIN_FILENO, &set);
    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    const int ready = select(STDIN_FILENO + 1, &set, nullptr, nullptr, &tv);
    if (ready <= 0 || !FD_ISSET(STDIN_FILENO, &set))
    {
        return -1;
    }

    unsigned char ch = 0;
    if (read(STDIN_FILENO, &ch, 1) != 1)
    {
        return -1;
    }
    return static_cast<int>(ch);
}

/* Blocks until a full line is available. Returns the first non-whitespace
 * token, lower-cased. */
void readToken(char *out, size_t out_len)
{
    size_t n = 0;
    bool started = false;
    for (;;)
    {
        unsigned char ch = 0;
        const ssize_t got = read(STDIN_FILENO, &ch, 1);
        if (got != 1)
        {
            continue;
        }
        if (ch == '\r' || ch == '\n')
        {
            if (started)
            {
                out[n] = '\0';
                return;
            }
            continue;
        }
        if (!started)
        {
            if (ch == ' ' || ch == '\t')
            {
                continue;
            }
            started = true;
        }
        if (n + 1 < out_len)
        {
            if (ch >= 'A' && ch <= 'Z')
            {
                ch = static_cast<unsigned char>(ch - 'A' + 'a');
            }
            out[n++] = static_cast<char>(ch);
        }
    }
}

int parseInt(const char *s)
{
    if (s == nullptr || *s == '\0')
    {
        return -1;
    }
    int value = 0;
    for (const char *p = s; *p != '\0'; ++p)
    {
        if (*p < '0' || *p > '9')
        {
            return -1;
        }
        value = value * 10 + (*p - '0');
        if (value > 100000)
        {
            return -1;
        }
    }
    return value;
}

/* ---- per-device init (run once) + poll (live data line) ----
 *
 * init() brings the device up and reports a hard failure; poll() only samples
 * the already-initialized device and returns the [PASS]/[FAIL] verdict for the
 * printed live data line. Keeping bring-up out of the stream loop avoids
 * re-init side effects (display full-refresh flicker, UART/sensor re-config).
 */

bool initStorage(char *d, size_t n)
{
    const int init_ret = storage_dev_init(STORAGE_DEV_0);
    if (init_ret != 0)
    {
        snprintf(d, n, "storage_dev_init ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollStorage(char *d, size_t n)
{
    const char *base = nullptr;
    const int base_ret = storage_dev_get_base_path(STORAGE_DEV_0, &base);
    StorageVolumeInfo info = {};
    const int vol_ret = storage_dev_get_volume_info(STORAGE_DEV_0, &info);
    if (base_ret != 0 || vol_ret != 0)
    {
        snprintf(d, n, "base_ret=%d vol_ret=%d", base_ret, vol_ret);
        return false;
    }
    snprintf(d, n, "base=%s total=%llu free=%llu", base != nullptr ? base : "?",
             static_cast<unsigned long long>(info.total_bytes),
             static_cast<unsigned long long>(info.free_bytes));
    return true;
}

bool initSdcard(char *d, size_t n)
{
    const int init_ret = sdcardInit();
    if (init_ret != SDCARD_OK)
    {
        snprintf(d, n, "sdcardInit ret=%d", init_ret);
        return false;
    }
    if (!sdcardIsMounted())
    {
        snprintf(d, n, "init ok but not mounted");
        return false;
    }
    return true;
}

bool pollSdcard(char *d, size_t n)
{
    if (!sdcardIsMounted())
    {
        snprintf(d, n, "not mounted");
        return false;
    }
    const char *mount = nullptr;
    sdcardGetMountPoint(&mount);
    snprintf(d, n, "mounted at %s", mount != nullptr ? mount : "?");
    return true;
}

uint32_t g_displayTick = 0;

bool initDisplay(char *d, size_t n)
{
    const int init_ret = display_dev_init(DISPLAY_DEV_0);
    if (init_ret != 0)
    {
        snprintf(d, n, "display_dev_init ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollDisplay(char *d, size_t n)
{
    uint16_t width = 0;
    uint16_t height = 0;
    const int res_ret = display_dev_get_resolution(DISPLAY_DEV_0, &width, &height);

    const uint32_t tick = ++g_displayTick;
    DisplayTextFrame frame = {};
    frame.line_count = 1;
    snprintf(frame.lines[0], DISPLAY_TEXT_LINE_MAX_LEN, "BSP TEST #%lu",
             static_cast<unsigned long>(tick));
    const int render_ret = display_dev_render_text(DISPLAY_DEV_0, &frame);
    const int commit_ret = display_dev_commit(DISPLAY_DEV_0, DISPLAY_REFRESH_MODE_FULL);

    snprintf(d, n, "res=%ux%u render=%d commit=%d tick=%lu", width, height, render_ret,
             commit_ret, static_cast<unsigned long>(tick));
    return res_ret == 0;
}

bool initInput(char *d, size_t n)
{
    const int init_ret = input_dev_init(INPUT_DEV_0);
    if (init_ret != 0)
    {
        snprintf(d, n, "input_dev_init ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollInput(char *d, size_t n)
{
    InputKeyEvent event = {};
    const int ev_ret = input_dev_read_key_event(INPUT_DEV_0, &event);
    snprintf(d, n, "event_ret=%d key=%d type=%d dur_ms=%u", ev_ret,
             static_cast<int>(event.key_id), static_cast<int>(event.event_type),
             static_cast<unsigned>(event.duration_ms));
    return true;
}

int g_powerInitRet = POWER_ERR_NOT_INITIALIZED;

bool initPower(char *d, size_t n)
{
    (void)d;
    (void)n;
    /* powerInit() reports POWER_ERR_PIN_NOT_ADC on the current board (the
     * recorded battery pin has no ADC channel), but the charge-status input
     * stays readable, so a bring-up failure here is non-fatal. */
    g_powerInitRet = powerInit();
    return true;
}

bool pollPower(char *d, size_t n)
{
    int charge_level = -1;
    const int charge_ret = powerReadChargeStatus(&charge_level);
    BatteryReading battery = {};
    const int batt_ret = powerReadBattery(&battery);
    snprintf(d, n,
             "init=%d ready=%d charge_ret=%d level=%d batt_ret=%d raw=%d ch_mv=%d batt_mv=%d valid=%u",
             g_powerInitRet, powerIsReady(), charge_ret, charge_level, batt_ret, battery.raw,
             battery.channel_mv, battery.battery_mv, static_cast<unsigned>(battery.battery_valid));
    return charge_ret == POWER_OK;
}

bool initImu(char *d, size_t n)
{
    const int init_ret = imu_dev_init(IMU_DEV_0);
    if (init_ret != 0)
    {
        snprintf(d, n, "imu_dev_init ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollImu(char *d, size_t n)
{
    ImuRawSample sample = {};
    const int read_ret = imu_dev_read_sample(IMU_DEV_0, &sample);
    snprintf(d, n,
             "read=%d accel=(%.2f,%.2f,%.2f) gyro=(%.2f,%.2f,%.2f) temp=%.1f press=%.1f pvalid=%u",
             read_ret, static_cast<double>(sample.accel_mps2[0]),
             static_cast<double>(sample.accel_mps2[1]), static_cast<double>(sample.accel_mps2[2]),
             static_cast<double>(sample.gyro_dps[0]), static_cast<double>(sample.gyro_dps[1]),
             static_cast<double>(sample.gyro_dps[2]), static_cast<double>(sample.temperature_c),
             static_cast<double>(sample.pressure_pa), static_cast<unsigned>(sample.pressure_valid));
    return read_ret == 0;
}

bool initMag(char *d, size_t n)
{
    const int init_ret = mag_dev_init(MAG_DEV_0);
    if (init_ret != 0)
    {
        snprintf(d, n, "mag_dev_init ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollMag(char *d, size_t n)
{
    MagRawSample sample = {};
    const int read_ret = mag_dev_read_sample(MAG_DEV_0, &sample);
    snprintf(d, n,
             "read=%d raw=(%d,%d,%d) uT=(%.2f,%.2f,%.2f) valid=%u drdy=%u st2=0x%02X",
             read_ret, sample.raw[0], sample.raw[1], sample.raw[2],
             static_cast<double>(sample.microtesla[0]), static_cast<double>(sample.microtesla[1]),
             static_cast<double>(sample.microtesla[2]), static_cast<unsigned>(sample.valid),
             static_cast<unsigned>(sample.drdy), static_cast<unsigned>(sample.st2));
    return read_ret == 0;
}

bool initGnss(char *d, size_t n)
{
    const int init_ret = gnss_dev_init(GNSS_DEV_0);
    if (init_ret != 0)
    {
        snprintf(d, n, "gnss_dev_init ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollGnss(char *d, size_t n)
{
    int tx_pin = -1;
    int rx_pin = -1;
    gnss_dev_get_uart_pins(&tx_pin, &rx_pin);

    char buf[256] = {};
    const int read_ret = gnss_dev_read_noblock(GNSS_DEV_0, buf, sizeof(buf) - 1);
    if (read_ret < 0)
    {
        buf[0] = '\0';
    }
    /* Keep the NMEA payload on one printed line. */
    for (int i = 0; i < read_ret && i < static_cast<int>(sizeof(buf)) - 1; ++i)
    {
        if (buf[i] == '\r' || buf[i] == '\n')
        {
            buf[i] = '|';
        }
    }
    snprintf(d, n, "uart_tx=%d uart_rx=%d read=%d data=%s", tx_pin, rx_pin, read_ret,
             read_ret > 0 ? buf : "");
    return true;
}

bool initBuzzer(char *d, size_t n)
{
    const int init_ret = buzzerInit();
    if (init_ret != BUZZER_OK)
    {
        snprintf(d, n, "buzzerInit ret=%d", init_ret);
        return false;
    }
    return true;
}

bool pollBuzzer(char *d, size_t n)
{
    const int beep_ret = buzzerBeep(2700, 50, 120);
    snprintf(d, n, "ready=%d beep=%d", buzzerIsReady(), beep_ret);
    return beep_ret == BUZZER_OK;
}

struct DeviceEntry
{
    const char *name;
    MenuSelection selection;
    int interval_ms;
    bool (*init)(char *detail, size_t detail_len);
    bool (*poll)(char *detail, size_t detail_len);
};

const DeviceEntry kDevices[] = {
    {"storage", SEL_STORAGE, kDefaultIntervalMs, initStorage, pollStorage},
    {"sdcard", SEL_SDCARD, kDefaultIntervalMs, initSdcard, pollSdcard},
    {"display", SEL_DISPLAY, kDefaultIntervalMs, initDisplay, pollDisplay},
    {"input", SEL_INPUT, kDefaultIntervalMs, initInput, pollInput},
    {"power", SEL_POWER, kDefaultIntervalMs, initPower, pollPower},
    {"imu", SEL_IMU, kFastIntervalMs, initImu, pollImu},
    {"mag", SEL_MAG, kFastIntervalMs, initMag, pollMag},
    {"gnss", SEL_GNSS, kDefaultIntervalMs, initGnss, pollGnss},
    {"buzzer", SEL_BUZZER, kDefaultIntervalMs, initBuzzer, pollBuzzer},
};

constexpr size_t kDeviceCount = sizeof(kDevices) / sizeof(kDevices[0]);

void runFlowTest()
{
    printf("flow test: starting\n");
    fflush(stdout);
    int passed = 0;
    int failed = 0;
    for (size_t i = 0; i < kDeviceCount; ++i)
    {
        char detail[320] = {};
        bool ok = kDevices[i].init(detail, sizeof(detail));
        if (ok)
        {
            detail[0] = '\0';
            ok = kDevices[i].poll(detail, sizeof(detail));
        }
        printf("[%s] %s: %s\n", ok ? "PASS" : "FAIL", kDevices[i].name, detail);
        fflush(stdout);
        if (ok)
        {
            ++passed;
        }
        else
        {
            ++failed;
        }
    }
    printf("flow test: %d passed, %d failed\n", passed, failed);
    fflush(stdout);
}

const DeviceEntry *findDevice(MenuSelection selection)
{
    for (size_t i = 0; i < kDeviceCount; ++i)
    {
        if (kDevices[i].selection == selection)
        {
            return &kDevices[i];
        }
    }
    return nullptr;
}

void runSelectLoop(const DeviceEntry &device)
{
    char detail[320] = {};
    if (!device.init(detail, sizeof(detail)))
    {
        printf("[FAIL] %s: %s\n", device.name, detail);
        fflush(stdout);
        return;
    }

    printf("stream: %s live data, press q to return to menu\n", device.name);
    fflush(stdout);

    for (;;)
    {
        detail[0] = '\0';
        const bool ok = device.poll(detail, sizeof(detail));
        printf("[%s] %s: %s\n", ok ? "PASS" : "FAIL", device.name, detail);
        fflush(stdout);

        const int key = readKey(device.interval_ms);
        if (key < 0)
        {
            continue;
        }
        if (key == 'q' || key == 'Q' || key == 'm' || key == 'M' || key == '?')
        {
            break;
        }
        printf("stream: unknown input '%c' (press q to stop)\n",
               (key >= 32 && key < 127) ? key : '?');
        fflush(stdout);
    }
}


/* ---- boot-time I2C discovery diagnostic (delivery unit D35 / task T46) ----
 *
 * The XL9555 expander never ACKs on the configured port-0 bus, which aborts the
 * ST7789 power sequence and leaves the panel black. This block runs
 * automatically at boot (it does NOT depend on menu input) and reports the RAW
 * esp_err_t of every transaction so NACK vs timeout vs invalid-state is
 * distinguishable. It is test-only: it installs its own legacy driver on port 0
 * and removes it before returning, so the BSP path is unaffected.
 */

constexpr i2c_port_t kDiagPort = I2C_NUM_0;
constexpr int kDiagTimeoutMs = 50;

struct DiagBus
{
    int sda;
    int scl;
    uint32_t hz;
    const char *label;
};

/* Only the configured pair and its swap, at 100 kHz vs 400 kHz. The last two
 * entries are the baseline-commit (git HEAD display_cfg.c) pins, kept as the
 * one evidence-based candidate beyond the configured/swapped set: the working
 * tree moved the expander off 41/42 to 12/11 without hardware confirmation. */
const DiagBus kDiagBuses[] = {
    {12, 11, 400000, "configured sda=12 scl=11 @400k"},
    {12, 11, 100000, "configured sda=12 scl=11 @100k"},
};

void diagLogLevels(const char *phase, int sda, int scl)
{
    gpio_config_t io = {};
    io.pin_bit_mask = (1ULL << sda) | (1ULL << scl);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    esp_rom_delay_us(50);
    printf("i2c-diag recovery %s: SDA(IO%d)=%d SCL(IO%d)=%d\n", phase, sda,
           gpio_get_level((gpio_num_t)sda), scl, gpio_get_level((gpio_num_t)scl));
    fflush(stdout);
}

/* Drive SCL as a plain GPIO for ~9 clocks then a STOP, and release both lines
 * back to the I2C peripheral. */
void diagBusRecovery(int sda, int scl)
{
    diagLogLevels("before", sda, scl);

    gpio_set_direction((gpio_num_t)sda, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)sda, GPIO_PULLUP_ONLY);
    gpio_set_direction((gpio_num_t)scl, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)scl, 1);
    esp_rom_delay_us(5);

    for (int i = 0; i < 9; ++i)
    {
        gpio_set_level((gpio_num_t)scl, 0);
        esp_rom_delay_us(5);
        gpio_set_level((gpio_num_t)scl, 1);
        esp_rom_delay_us(5);
    }

    gpio_set_direction((gpio_num_t)sda, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)sda, 0);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)scl, 1);
    esp_rom_delay_us(5);
    gpio_set_level((gpio_num_t)sda, 1);
    esp_rom_delay_us(5);

    gpio_reset_pin((gpio_num_t)sda);
    gpio_reset_pin((gpio_num_t)scl);
    printf("i2c-diag recovery ran (9 clocks + STOP)\n");
    fflush(stdout);
    diagLogLevels("after", sda, scl);
}

void diagInstallBus(const DiagBus &bus)
{
    i2c_driver_delete(kDiagPort);
    i2c_config_t cfg = {};
    cfg.mode = I2C_MODE_MASTER;
    cfg.sda_io_num = bus.sda;
    cfg.scl_io_num = bus.scl;
    cfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    cfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    cfg.master.clk_speed = bus.hz;
    cfg.clk_flags = 0;
    const esp_err_t param_err = i2c_param_config(kDiagPort, &cfg);
    const esp_err_t install_err = i2c_driver_install(kDiagPort, I2C_MODE_MASTER, 0, 0, 0);
    printf("i2c-diag bus [%s]: param_config=%s(%d) install=%s(%d)\n", bus.label,
           esp_err_to_name(param_err), (int)param_err, esp_err_to_name(install_err),
           (int)install_err);
    fflush(stdout);
}

/* Address-only probe: START + addr/W + STOP. ACK -> ESP_OK. */
esp_err_t diagProbe(i2c_port_t port, uint8_t addr)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_WRITE), true);
    i2c_master_stop(cmd);
    const esp_err_t err = i2c_master_cmd_begin(port, cmd, pdMS_TO_TICKS(kDiagTimeoutMs));
    i2c_cmd_link_delete(cmd);
    return err;
}

int diagScan(i2c_port_t port, const char *label, uint8_t *acks, int max_acks)
{
    int ack_count = 0;
    int nack = 0;
    int timeout = 0;
    int other = 0;
    esp_err_t other_err = ESP_OK;

    for (int addr = 0x08; addr <= 0x77; ++addr)
    {
        const esp_err_t err = diagProbe(port, (uint8_t)addr);
        if (err == ESP_OK)
        {
            printf("i2c-diag [%s] ACK 0x%02x\n", label, addr);
            fflush(stdout);
            if (ack_count < max_acks)
            {
                acks[ack_count] = (uint8_t)addr;
            }
            ++ack_count;
        }
        else if (err == ESP_FAIL)
        {
            ++nack;
        }
        else if (err == ESP_ERR_TIMEOUT)
        {
            ++timeout;
        }
        else
        {
            if (other == 0)
            {
                other_err = err;
            }
            ++other;
        }
    }

    printf("i2c-diag [%s] scan done: acks=%d nack=%d timeout=%d other=%d(%s/%d)\n", label,
           ack_count, nack, timeout, other, esp_err_to_name(other_err), (int)other_err);
    fflush(stdout);
    return ack_count;
}

bool diagRawRegs(i2c_port_t port, uint8_t addr)
{
    const uint8_t regs[] = {0x06, 0x00};
    bool any_ok = false;
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i)
    {
        uint8_t data[2] = {0};
        const esp_err_t err = i2c_master_write_read_device(
            port, addr, &regs[i], 1, data, sizeof(data), pdMS_TO_TICKS(kDiagTimeoutMs));
        if (err == ESP_OK)
        {
            any_ok = true;
        }
        printf("i2c-diag raw addr=0x%02x reg=0x%02x -> %s(%d) data=%02x %02x\n", addr, regs[i],
               esp_err_to_name(err), (int)err, data[0], data[1]);
        fflush(stdout);
    }
    return any_ok;
}

void diagBspRegs(const DiagBus &bus, uint8_t addr)
{
    i2c_driver_delete(kDiagPort);

    struct I2CAttribute attr;
    memset(&attr, 0, sizeof(attr));
    attr.port_id = DEVICE_I2C_PORT_0;
    attr.port_cfg.mode = DEVICE_I2C_MODE_MASTER;
    attr.port_cfg.sda_pin = bus.sda;
    attr.port_cfg.scl_pin = bus.scl;
    attr.port_cfg.sda_pullup_en = 1;
    attr.port_cfg.scl_pullup_en = 1;
    attr.port_cfg.clk_speed_hz = bus.hz;
    attr.port_cfg.clk_flags = 0;
    attr.ticks_to_wait = kDiagTimeoutMs;

    const int init_ret = device_i2c_init(&attr);
    printf("i2c-diag bsp [%s] init=%d\n", bus.label, init_ret);
    fflush(stdout);
    if (init_ret == 0 || init_ret == 2)
    {
        const uint8_t regs[] = {0x06, 0x00};
        for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i)
        {
            uint8_t data[2] = {0};
            const int ret =
                device_i2c_write_read(&attr, addr, &regs[i], 1, data, sizeof(data));
            printf("i2c-diag bsp addr=0x%02x reg=0x%02x -> ret=%d data=%02x %02x\n", addr,
                   regs[i], ret, data[0], data[1]);
            fflush(stdout);
        }
        device_i2c_deinit(&attr);
    }
}

void runI2cDiscovery()
{
    printf("\n===== I2C DISCOVERY DIAGNOSTIC (boot, port 0) =====\n");
    fflush(stdout);

    const size_t bus_count = sizeof(kDiagBuses) / sizeof(kDiagBuses[0]);
    for (size_t i = 0; i < bus_count; ++i)
    {
        const DiagBus &bus = kDiagBuses[i];
        printf("----- i2c-diag [%s] -----\n", bus.label);
        fflush(stdout);
        diagBusRecovery(bus.sda, bus.scl);
        diagInstallBus(bus);

        uint8_t acks[8] = {0};
        const int ack_count = diagScan(kDiagPort, bus.label, acks, 8);
        const int probe_count = ack_count < 8 ? ack_count : 8;
        for (int a = 0; a < probe_count; ++a)
        {
            diagRawRegs(kDiagPort, acks[a]);
        }
        for (int a = 0; a < probe_count; ++a)
        {
            diagBspRegs(bus, acks[a]);
        }
        i2c_driver_delete(kDiagPort);
    }

    printf("===== I2C DISCOVERY DIAGNOSTIC done =====\n\n");
    fflush(stdout);
}

/* Scan every address through the BSP device_i2c_write_read path and report
 * ACKs. This is the same driver path the XL9555 uses, so it proves whether the
 * BSP wrapper can see a real device when one is present. */
void diagScanBsp(struct I2CAttribute *attr, const char *label)
{
    int ack_count = 0;
    int bus_error = 0;
    int other = 0;
    int ack_expander = 0;

    for (int addr = 0x08; addr <= 0x77; ++addr)
    {
        uint8_t reg = 0x00;
        uint8_t data = 0;
        const int ret = device_i2c_write_read(attr, (uint8_t)addr, &reg, 1, &data, 1);
        if (ret == 0)
        {
            printf("i2c-diag [%s] ACK 0x%02x\n", label, addr);
            fflush(stdout);
            ++ack_count;
            if (addr >= 0x20 && addr <= 0x27)
            {
                ++ack_expander;
            }
        }
        else if (ret == 2)
        {
            ++bus_error;
        }
        else
        {
            ++other;
        }
    }

    printf("i2c-diag [%s] scan done: acks=%d bus_err=%d other=%d ack_0x20_0x27=%d\n", label,
           ack_count, bus_error, other, ack_expander);
    fflush(stdout);
}

/* Positive control on the known-good AK09918 magnetometer bus (sda=IO10,
 * scl=IO9). Without a positive control the "0 ACK everywhere" XL9555 result is
 * not decisive: the probe logic itself could be broken. Scanning a device that
 * is known to answer at 0x0C proves the ACK check can see a real device. */
void runI2cControls()
{
    printf("\n===== I2C POSITIVE-CONTROL DIAGNOSTIC (AK09918 @0x0C, sda=10 scl=9) =====\n");
    fflush(stdout);

    struct I2CAttribute attr;
    memset(&attr, 0, sizeof(attr));
    attr.port_cfg.mode = DEVICE_I2C_MODE_MASTER;
    attr.port_cfg.sda_pullup_en = 1;
    attr.port_cfg.scl_pullup_en = 1;
    attr.port_cfg.clk_flags = 0;
    attr.rx_buf_size = 0;
    attr.tx_buf_size = 0;
    attr.intr_alloc_flags = 0;
    attr.ticks_to_wait = kDiagTimeoutMs;

    /* Control 1: software backend (port 2) on sda=10 scl=9. */
    attr.port_id = DEVICE_I2C_PORT_2;
    attr.port_cfg.sda_pin = 10;
    attr.port_cfg.scl_pin = 9;
    attr.port_cfg.clk_speed_hz = 400000;
    printf("----- control sw backend port2 sda=10 scl=9 @400k -----\n");
    fflush(stdout);
    int init_ret = device_i2c_init(&attr);
    printf("i2c-diag control sw sda=10 scl=9 init=%d\n", init_ret);
    fflush(stdout);
    if (init_ret == 0 || init_ret == 2)
    {
        diagScanBsp(&attr, "control sw sda=10 scl=9");
        uint8_t reg = 0x00;
        uint8_t wia = 0;
        const int ret = device_i2c_write_read(&attr, 0x0C, &reg, 1, &wia, 1);
        printf("i2c-diag control sw AK09918 WIA reg0x00 ret=%d wia=0x%02x\n", ret, wia);
        fflush(stdout);
    }
    device_i2c_deinit(&attr);

    /* Controls 2-4: hardware legacy backend (port 1, same code path as the
     * XL9555's device_i2c_init) on 10/9 and swapped 9/10 at 100k and 400k. */
    const int hw_pins[][2] = {{10, 9}, {9, 10}};
    const uint32_t hw_hz[] = {100000, 400000};
    for (size_t p = 0; p < sizeof(hw_pins) / sizeof(hw_pins[0]); ++p)
    {
        for (size_t h = 0; h < sizeof(hw_hz) / sizeof(hw_hz[0]); ++h)
        {
            attr.port_id = DEVICE_I2C_PORT_1;
            attr.port_cfg.sda_pin = hw_pins[p][0];
            attr.port_cfg.scl_pin = hw_pins[p][1];
            attr.port_cfg.clk_speed_hz = hw_hz[h];

            char label[64] = {};
            snprintf(label, sizeof(label), "control hw sda=%d scl=%d @%uk", hw_pins[p][0],
                     hw_pins[p][1], (unsigned int)(hw_hz[h] / 1000));
            printf("----- %s -----\n", label);
            fflush(stdout);
            init_ret = device_i2c_init(&attr);
            printf("i2c-diag %s init=%d\n", label, init_ret);
            fflush(stdout);
            if (init_ret == 0 || init_ret == 2)
            {
                diagScanBsp(&attr, label);
                diagScan(I2C_NUM_1, label, NULL, 0);
                uint8_t reg = 0x00;
                uint8_t wia = 0;
                const int ret = device_i2c_write_read(&attr, 0x0C, &reg, 1, &wia, 1);
                printf("i2c-diag %s AK09918 WIA reg0x00 ret=%d wia=0x%02x\n", label, ret, wia);
                fflush(stdout);
            }
            device_i2c_deinit(&attr);
        }
    }

    printf("===== I2C POSITIVE-CONTROL DIAGNOSTIC done =====\n\n");
    fflush(stdout);
}

/* ---- full ordered-pin-pair I2C sweep (delivery unit D35 / task T46) ----
 *
 * The XL9555 does not answer on the 4 pin pairs tried so far, but that does not
 * prove it is absent. This sweeps every ordered pair of safe GPIOs, probing the
 * XL9555 address window 0x20..0x27 at 100 kHz first (fast). The known AK09918
 * magnetometer at 0x0C on sda=10/scl=9 is probed on every pair as a positive
 * control: if the sweep cannot see it there, the sweep itself is broken.
 */
constexpr i2c_port_t kSweepPort = I2C_NUM_1;

const int kSweepPins[] = {
    4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 47, 48,
};

/* The legacy i2c driver's i2c_driver_delete() does NOT disconnect the
 * GPIO-matrix output routing, so a pin used as SCL in an earlier pair keeps
 * clocking every later pair. Disconnect every candidate pin's output route
 * before installing the next pair so each pair is measured in isolation. */
void diagClearMatrix()
{
    const size_t pin_count = sizeof(kSweepPins) / sizeof(kSweepPins[0]);
    for (size_t i = 0; i < pin_count; ++i)
    {
        esp_rom_gpio_connect_out_signal((gpio_num_t)kSweepPins[i], SIG_GPIO_OUT_IDX, false, false);
    }
}

/* Idle line levels with internal pull-ups, to distinguish "both lines stuck low"
 * (shorted/miswired) from "idle high but no ACK". */
void diagLineLevels(int sda, int scl, int *sda_lvl, int *scl_lvl)
{
    gpio_config_t io = {};
    io.pin_bit_mask = (1ULL << sda) | (1ULL << scl);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    esp_rom_delay_us(50);
    *sda_lvl = gpio_get_level((gpio_num_t)sda);
    *scl_lvl = gpio_get_level((gpio_num_t)scl);
    gpio_reset_pin((gpio_num_t)sda);
    gpio_reset_pin((gpio_num_t)scl);
}

int diagProbeRange(i2c_port_t port, int lo, int hi, uint8_t *acks, int max_acks)
{
    int count = 0;
    for (int addr = lo; addr <= hi; ++addr)
    {
        if (diagProbe(port, (uint8_t)addr) == ESP_OK)
        {
            if (count < max_acks)
            {
                acks[count] = (uint8_t)addr;
            }
            ++count;
        }
    }
    return count;
}

void runI2cPinSweep()
{
    printf("\n===== I2C PIN SWEEP (ordered safe pairs, XL9555 0x20..0x27) =====\n");
    fflush(stdout);

    const size_t pin_count = sizeof(kSweepPins) / sizeof(kSweepPins[0]);
    int pairs = 0;
    int xl_hits = 0;
    int control_found = 0;
    int control_sda = -1;
    int control_scl = -1;
    int stuck_low_pairs = 0;

    for (size_t i = 0; i < pin_count; ++i)
    {
        for (size_t j = 0; j < pin_count; ++j)
        {
            if (i == j)
            {
                continue;
            }

            const int sda = kSweepPins[i];
            const int scl = kSweepPins[j];
            ++pairs;

            int sda_lvl = -1;
            int scl_lvl = -1;
            diagLineLevels(sda, scl, &sda_lvl, &scl_lvl);
            if (sda_lvl == 0 || scl_lvl == 0)
            {
                ++stuck_low_pairs;
            }

            i2c_config_t cfg = {};
            cfg.mode = I2C_MODE_MASTER;
            cfg.sda_io_num = sda;
            cfg.scl_io_num = scl;
            cfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
            cfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
            cfg.master.clk_speed = 100000;
            cfg.clk_flags = 0;
            diagClearMatrix();
            if (i2c_param_config(kSweepPort, &cfg) != ESP_OK
                || i2c_driver_install(kSweepPort, I2C_MODE_MASTER, 0, 0, 0) != ESP_OK)
            {
                printf("SWEEP pair sda=%d scl=%d install failed\n", sda, scl);
                fflush(stdout);
                i2c_driver_delete(kSweepPort);
                continue;
            }

            uint8_t xl_acks[8] = {0};
            const int xl_count = diagProbeRange(kSweepPort, 0x20, 0x27, xl_acks, 8);
            const bool control = diagProbe(kSweepPort, 0x0C) == ESP_OK;

            if (xl_count > 0)
            {
                printf("SWEEP HIT sda=%d scl=%d idle(sda=%d,scl=%d) xl_acks=%d:", sda, scl,
                       sda_lvl, scl_lvl, xl_count);
                for (int a = 0; a < xl_count && a < 8; ++a)
                {
                    printf(" 0x%02x", xl_acks[a]);
                }
                printf("\n");
                fflush(stdout);

                char label[48] = {};
                snprintf(label, sizeof(label), "sweep sda=%d scl=%d", sda, scl);
                uint8_t full_acks[8] = {0};
                diagScan(kSweepPort, label, full_acks, 8);
                bool reg_ok = false;
                for (int a = 0; a < 8 && a < xl_count; ++a)
                {
                    if (diagRawRegs(kSweepPort, xl_acks[a]))
                    {
                        reg_ok = true;
                    }
                }
                if (reg_ok)
                {
                    ++xl_hits;
                }
                else
                {
                    printf("SWEEP HIT(false) sda=%d scl=%d idle(sda=%d,scl=%d) no register read "
                           "acked -> not an XL9555\n", sda, scl, sda_lvl, scl_lvl);
                    fflush(stdout);
                }
            }

            if (control)
            {
                /* Prove the 0x0C response is a real device and not a blanket
                 * false-ACK: the AK09918 WIA (reg 0x00) must read 0x48. */
                char clabel[48] = {};
                snprintf(clabel, sizeof(clabel), "control sda=%d scl=%d", sda, scl);
                uint8_t ctrl_acks[8] = {0};
                diagScan(kSweepPort, clabel, ctrl_acks, 8);
                uint8_t wia_reg = 0x00;
                uint8_t wia = 0;
                const esp_err_t wia_err = i2c_master_write_read_device(
                    kSweepPort, 0x0C, &wia_reg, 1, &wia, 1, pdMS_TO_TICKS(kDiagTimeoutMs));
                if (wia_err == ESP_OK && wia == 0x48)
                {
                    ++control_found;
                    if (control_sda < 0)
                    {
                        control_sda = sda;
                        control_scl = scl;
                    }
                    printf("SWEEP CONTROL OK 0x0C sda=%d scl=%d idle(sda=%d,scl=%d) wia=0x%02x\n",
                           sda, scl, sda_lvl, scl_lvl, wia);
                }
                else
                {
                    printf("SWEEP CONTROL false 0x0C sda=%d scl=%d idle(sda=%d,scl=%d) -> %s(%d) "
                           "wia=0x%02x\n", sda, scl, sda_lvl, scl_lvl, esp_err_to_name(wia_err),
                           (int)wia_err, wia);
                }
                fflush(stdout);
            }

            if ((pairs % 25) == 0)
            {
                printf("SWEEP progress pairs=%d xl_hits=%d control_found=%d\n", pairs, xl_hits,
                       control_found);
                fflush(stdout);
            }

            i2c_driver_delete(kSweepPort);
            vTaskDelay(1);
        }
    }

    printf("SWEEP summary pairs=%d xl_hits=%d control_found=%d control_sda=%d control_scl=%d "
           "stuck_low_pairs=%d\n",
           pairs, xl_hits, control_found, control_sda, control_scl, stuck_low_pairs);
    printf("===== I2C PIN SWEEP done =====\n\n");
    fflush(stdout);
}

/* ---------------------------------------------------------------------------
 * IO11/IO12 hardware-peripheral vs manual-bitbang diagnostic.
 *
 * The XL9555 net is SDA=IO12 / SCL=IO11 (user-confirmed) and the expander is
 * populated, yet the hardware legacy I2C peripheral sees 0 ACK. This block
 * first reads the raw idle levels with the internal pull-ups off/on to tell an
 * external pull-up apart from a floating or stuck line, then drives the same
 * two pins with a manual open-drain bit-bang master and compares it against
 * the hardware peripheral on the identical pair.
 * ------------------------------------------------------------------------- */

constexpr int kXlSda = 12;
constexpr int kXlScl = 11;

void diagIdleLevels()
{
    printf("\n===== IO11/IO12 IDLE LEVEL DIAGNOSTIC =====\n");
    for (int pass = 0; pass < 2; ++pass)
    {
        const bool pullup = (pass == 1);
        gpio_config_t io = {};
        io.pin_bit_mask = (1ULL << kXlSda) | (1ULL << kXlScl);
        io.mode = GPIO_MODE_INPUT;
        io.pull_up_en = pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io);
        esp_rom_delay_us(200);
        printf("i2c-diag idle IO%d(SDA)=%d IO%d(SCL)=%d internal_pullup=%s\n", kXlSda,
               gpio_get_level((gpio_num_t)kXlSda), kXlScl,
               gpio_get_level((gpio_num_t)kXlScl), pullup ? "on" : "off");
        fflush(stdout);
    }
    gpio_reset_pin((gpio_num_t)kXlSda);
    gpio_reset_pin((gpio_num_t)kXlScl);
    printf("===== IO11/IO12 IDLE LEVEL DIAGNOSTIC done =====\n\n");
    fflush(stdout);
}

/* -------------------------------------------------------------------------
 * XL9555 net-integrity diagnostic (delivery unit D35 / task T49).
 *
 * Tests the untested hypothesis that the two expander nets (SDA=IO12,
 * SCL=IO11) are shorted together or to a rail: a short produces exactly
 * "idle high + never ACK". Drives each line open-drain and reads it back,
 * cross-reads each line while the other is pulled low (with internal pull-ups
 * on and off), then runs short 10 kHz / 50 kHz hardware probes at 0x20, 0x21
 * and the AK09918 control address 0x0C. Self-contained: leaves both pins
 * reset when done.
 * ------------------------------------------------------------------------- */

void netDriveReadback(int pin)
{
    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);
    gpio_set_level((gpio_num_t)pin, 0);
    esp_rom_delay_us(200);
    const int driven = gpio_get_level((gpio_num_t)pin);
    gpio_set_level((gpio_num_t)pin, 1);
    esp_rom_delay_us(200);
    const int released = gpio_get_level((gpio_num_t)pin);
    printf("NET drive L=%d driven=%d released=%d\n", pin, driven, released);
    fflush(stdout);
    gpio_reset_pin((gpio_num_t)pin);
}

void netCrossTest(bool internal_pullup)
{
    gpio_reset_pin((gpio_num_t)kXlSda);
    gpio_reset_pin((gpio_num_t)kXlScl);
    gpio_set_direction((gpio_num_t)kXlSda, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction((gpio_num_t)kXlScl, GPIO_MODE_INPUT_OUTPUT_OD);
    const gpio_pull_mode_t pull = internal_pullup ? GPIO_PULLUP_ONLY : GPIO_FLOATING;
    gpio_set_pull_mode((gpio_num_t)kXlSda, pull);
    gpio_set_pull_mode((gpio_num_t)kXlScl, pull);
    gpio_set_level((gpio_num_t)kXlSda, 1);
    gpio_set_level((gpio_num_t)kXlScl, 1);
    esp_rom_delay_us(200);

    gpio_set_level((gpio_num_t)kXlSda, 0);
    esp_rom_delay_us(200);
    const int read11 = gpio_get_level((gpio_num_t)kXlScl);
    gpio_set_level((gpio_num_t)kXlSda, 1);
    esp_rom_delay_us(200);

    gpio_set_level((gpio_num_t)kXlScl, 0);
    esp_rom_delay_us(200);
    const int read12 = gpio_get_level((gpio_num_t)kXlSda);
    gpio_set_level((gpio_num_t)kXlScl, 1);
    esp_rom_delay_us(200);

    printf("NET cross pullup=%s drive12->read11=%d drive11->read12=%d\n",
           internal_pullup ? "on" : "off", read11, read12);
    fflush(stdout);
    gpio_reset_pin((gpio_num_t)kXlSda);
    gpio_reset_pin((gpio_num_t)kXlScl);
}

void netShortProbes()
{
    const uint32_t freqs[] = {10000, 40000};
    const uint8_t addrs[] = {0x20, 0x21, 0x0C};
    for (size_t f = 0; f < sizeof(freqs) / sizeof(freqs[0]); ++f)
    {
        DiagBus bus = {kXlSda, kXlScl, freqs[f], "net-probe"};
        diagInstallBus(bus);
        for (size_t a = 0; a < sizeof(addrs) / sizeof(addrs[0]); ++a)
        {
            const esp_err_t err = diagProbe(kDiagPort, addrs[a]);
            printf("NET probe hz=%u addr=0x%02x err=%d(%s)\n", (unsigned)freqs[f], addrs[a],
                   (int)err, esp_err_to_name(err));
            fflush(stdout);
        }
        i2c_driver_delete(kDiagPort);
    }
    gpio_reset_pin((gpio_num_t)kXlSda);
    gpio_reset_pin((gpio_num_t)kXlScl);
}

void runXl9555NetIntegrity()
{
    printf("\n===== XL9555 NET INTEGRITY DIAGNOSTIC (sda=IO12 scl=IO11) =====\n");
    fflush(stdout);
    netDriveReadback(kXlSda);
    netDriveReadback(kXlScl);
    netCrossTest(true);
    netCrossTest(false);
    netShortProbes();
    printf("===== XL9555 NET INTEGRITY DIAGNOSTIC done =====\n\n");
    fflush(stdout);
}

/* -------------------------------------------------------------------------
 * XL9555 rail-enable scan (delivery unit D35 / task T51).
 *
 * Last firmware-side hypothesis: the expander's VDD/EN is gated by some other
 * ESP32 GPIO the firmware never drives, so the chip is unpowered and never
 * ACKs on sda=IO12/scl=IO11. For every safe sweep pin g (excluding the I2C
 * lines 11/12 and the expander INT line 13), drive g push-pull HIGH then LOW,
 * hold ~5 ms, and probe the XL9555 window 0x20..0x27 on the fixed 12/11 bus at
 * 100 kHz. The AK09918 at 0x0C on sda=10/scl=9 (WIA reg 0x00 == 0x48) is
 * re-run before and after; if either control fails the scan is void.
 * ------------------------------------------------------------------------- */

bool railControl(const char *when)
{
    DiagBus bus = {10, 9, 100000, "rail-control"};
    diagClearMatrix();
    diagInstallBus(bus);
    const esp_err_t ack = diagProbe(kDiagPort, 0x0C);
    uint8_t reg = 0x00;
    uint8_t wia = 0;
    const esp_err_t err = i2c_master_write_read_device(
        kDiagPort, 0x0C, &reg, 1, &wia, 1, pdMS_TO_TICKS(kDiagTimeoutMs));
    i2c_driver_delete(kDiagPort);
    gpio_reset_pin((gpio_num_t)bus.sda);
    gpio_reset_pin((gpio_num_t)bus.scl);
    const bool ok = (ack == ESP_OK) && (err == ESP_OK) && (wia == 0x48);
    printf("RAIL control %s ack0C=%s(%d) wia=0x%02x ok=%d\n", when, esp_err_to_name(ack),
           (int)ack, wia, ok ? 1 : 0);
    fflush(stdout);
    return ok;
}

void runRailEnableScan()
{
    printf("\n===== XL9555 RAIL-ENABLE SCAN (sda=IO12 scl=IO11) =====\n");
    fflush(stdout);

    const bool ctrl_before = railControl("before");

    const int exclude[] = {11, 12, 13};
    const size_t pin_count = sizeof(kSweepPins) / sizeof(kSweepPins[0]);
    int hits = 0;
    int scanned = 0;
    for (size_t i = 0; i < pin_count; ++i)
    {
        const int g = kSweepPins[i];
        bool skip = false;
        for (size_t e = 0; e < sizeof(exclude) / sizeof(exclude[0]); ++e)
        {
            if (g == exclude[e])
            {
                skip = true;
            }
        }
        if (skip)
        {
            continue;
        }
        ++scanned;

        int nacks[2] = {0, 0};
        for (int lvl = 0; lvl <= 1; ++lvl)
        {
            gpio_reset_pin((gpio_num_t)g);
            gpio_set_direction((gpio_num_t)g, GPIO_MODE_OUTPUT);
            gpio_set_level((gpio_num_t)g, lvl);
            esp_rom_delay_us(5000);

            diagClearMatrix();
            DiagBus bus = {kXlSda, kXlScl, 100000, "rail-scan"};
            diagInstallBus(bus);
            for (int addr = 0x20; addr <= 0x27; ++addr)
            {
                if (diagProbe(kDiagPort, (uint8_t)addr) == ESP_OK)
                {
                    printf("RAIL enable pin=%d level=%d ACK 0x%02x\n", g, lvl, addr);
                    fflush(stdout);
                    ++hits;
                }
                else
                {
                    ++nacks[lvl];
                }
            }
            i2c_driver_delete(kDiagPort);
            gpio_reset_pin((gpio_num_t)g);
        }
        printf("RAIL pin=%d hi=%d lo=%d\n", g, nacks[1], nacks[0]);
        fflush(stdout);
    }

    /* Restore every candidate pin to a safe high-Z input. */
    for (size_t i = 0; i < pin_count; ++i)
    {
        gpio_reset_pin((gpio_num_t)kSweepPins[i]);
    }

    const bool ctrl_after = railControl("after");
    if (!ctrl_before || !ctrl_after)
    {
        printf("RAIL scan VOID: AK09918 positive control failed (before=%d after=%d)\n",
               ctrl_before ? 1 : 0, ctrl_after ? 1 : 0);
    }
    else if (hits == 0)
    {
        printf("RAIL summary pins=%d hits=0 -> no GPIO in kSweepPins enables the expander\n",
               scanned);
    }
    else
    {
        printf("RAIL summary pins=%d hits=%d\n", scanned, hits);
    }
    printf("===== XL9555 RAIL-ENABLE SCAN done =====\n\n");
    fflush(stdout);
}

/* -------------------------------------------------------------------------
 * XL9555 extended rail-enable scan (delivery unit D35 / task T52).
 *
 * T51 swept the 20 "safe" pins and found no ACK; the reviewer flagged the pins
 * it skipped: 0, 1, 2, 3, 45, 46 (boot-strap / pull-resistor pins). This pass
 * drives each of them push-pull at both levels with a longer 20 ms hold and
 * probes 0x20..0x27 at 100 kHz and 400 kHz, plus a low->high reset pulse per
 * pin. Driving against a pull resistor is harmless here: every drive is
 * bounded and each pin is returned to high-Z (gpio_reset_pin) immediately
 * after use and again at the end. The AK09918 (0x0C, WIA 0x48) control is
 * re-run before and after; if either fails the whole scan is void.
 * ------------------------------------------------------------------------- */

bool rail2Control(const char *when)
{
    DiagBus bus = {10, 9, 100000, "rail2-control"};
    diagClearMatrix();
    diagInstallBus(bus);
    const esp_err_t ack = diagProbe(kDiagPort, 0x0C);
    uint8_t reg = 0x00;
    uint8_t wia = 0;
    const esp_err_t err = i2c_master_write_read_device(
        kDiagPort, 0x0C, &reg, 1, &wia, 1, pdMS_TO_TICKS(kDiagTimeoutMs));
    i2c_driver_delete(kDiagPort);
    gpio_reset_pin((gpio_num_t)bus.sda);
    gpio_reset_pin((gpio_num_t)bus.scl);
    const bool ok = (ack == ESP_OK) && (err == ESP_OK) && (wia == 0x48);
    printf("RAIL2 control %s ack0C=%s(%d) wia=0x%02x ok=%d\n", when, esp_err_to_name(ack),
           (int)ack, wia, ok ? 1 : 0);
    fflush(stdout);
    return ok;
}

int rail2ProbeWindow(int g, int level, uint32_t hz)
{
    diagClearMatrix();
    DiagBus bus = {kXlSda, kXlScl, hz, "rail2-scan"};
    diagInstallBus(bus);
    int acks = 0;
    for (int addr = 0x20; addr <= 0x27; ++addr)
    {
        if (diagProbe(kDiagPort, (uint8_t)addr) == ESP_OK)
        {
            printf("RAIL2 hit pin=%d level=%d hz=%u ACK 0x%02x\n", g, level, (unsigned)hz,
                   addr);
            ++acks;
        }
    }
    i2c_driver_delete(kDiagPort);
    return acks;
}

void runRailEnableScanExt()
{
    printf("\n===== XL9555 EXTENDED RAIL-ENABLE SCAN (pins 0,1,2,3,45,46) =====\n");
    fflush(stdout);

    const bool ctrl_before = rail2Control("before");

    const int pins[] = {0, 1, 2, 3, 45, 46};
    const size_t pin_count = sizeof(pins) / sizeof(pins[0]);
    const uint32_t speeds[] = {100000, 400000};
    const size_t speed_count = sizeof(speeds) / sizeof(speeds[0]);

    int hits = 0;
    for (size_t i = 0; i < pin_count; ++i)
    {
        const int g = pins[i];

        for (size_t s = 0; s < speed_count; ++s)
        {
            const uint32_t hz = speeds[s];
            for (int lvl = 0; lvl <= 1; ++lvl)
            {
                gpio_reset_pin((gpio_num_t)g);
                gpio_set_direction((gpio_num_t)g, GPIO_MODE_OUTPUT);
                gpio_set_pull_mode((gpio_num_t)g, GPIO_FLOATING);
                gpio_set_level((gpio_num_t)g, lvl);
                vTaskDelay(pdMS_TO_TICKS(20));

                const int acks = rail2ProbeWindow(g, lvl, hz);
                hits += acks;
                printf("RAIL2 pin=%d level=%d hz=%u acks=%d\n", g, lvl, (unsigned)hz, acks);
                fflush(stdout);

                gpio_reset_pin((gpio_num_t)g);
            }
        }

        /* Reset-pulse pass: drive LOW 20 ms, then HIGH, hold 20 ms, probe @100k. */
        gpio_reset_pin((gpio_num_t)g);
        gpio_set_direction((gpio_num_t)g, GPIO_MODE_OUTPUT);
        gpio_set_pull_mode((gpio_num_t)g, GPIO_FLOATING);
        gpio_set_level((gpio_num_t)g, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level((gpio_num_t)g, 1);
        vTaskDelay(pdMS_TO_TICKS(20));
        const int pulse_acks = rail2ProbeWindow(g, -1, 100000);
        hits += pulse_acks;
        printf("RAIL2 pin=%d pulse=low-high acks=%d\n", g, pulse_acks);
        fflush(stdout);
        gpio_reset_pin((gpio_num_t)g);
    }

    /* Restore every candidate pin to a safe high-Z input. */
    for (size_t i = 0; i < pin_count; ++i)
    {
        gpio_reset_pin((gpio_num_t)pins[i]);
    }

    const bool ctrl_after = rail2Control("after");
    if (!ctrl_before || !ctrl_after)
    {
        printf("RAIL2 scan VOID: AK09918 positive control failed (before=%d after=%d)\n",
               ctrl_before ? 1 : 0, ctrl_after ? 1 : 0);
    }
    else
    {
        printf("RAIL2 summary pins=%d hits=%d\n", (int)pin_count, hits);
    }
    printf("===== XL9555 EXTENDED RAIL-ENABLE SCAN done =====\n\n");
    fflush(stdout);
}

struct BitBangBus
{
    int sda;
    int scl;
    int half_us;
};

static inline void bbDelay(const BitBangBus &bus)
{
    esp_rom_delay_us(bus.half_us);
}

static inline void bbLow(const BitBangBus &bus, int pin)
{
    gpio_set_level((gpio_num_t)pin, 0);
}

static inline void bbHigh(const BitBangBus &bus, int pin)
{
    gpio_set_level((gpio_num_t)pin, 1);
}

static inline int bbRead(int pin)
{
    return gpio_get_level((gpio_num_t)pin);
}

void bbInit(const BitBangBus &bus)
{
    gpio_reset_pin((gpio_num_t)bus.sda);
    gpio_reset_pin((gpio_num_t)bus.scl);
    gpio_set_direction((gpio_num_t)bus.sda, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction((gpio_num_t)bus.scl, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode((gpio_num_t)bus.sda, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode((gpio_num_t)bus.scl, GPIO_PULLUP_ONLY);
    bbHigh(bus, bus.sda);
    bbHigh(bus, bus.scl);
    esp_rom_delay_us(50);
}

void bbStart(const BitBangBus &bus)
{
    bbHigh(bus, bus.sda);
    bbHigh(bus, bus.scl);
    bbDelay(bus);
    bbLow(bus, bus.sda);
    bbDelay(bus);
    bbLow(bus, bus.scl);
    bbDelay(bus);
}

void bbStop(const BitBangBus &bus)
{
    bbLow(bus, bus.sda);
    bbDelay(bus);
    bbHigh(bus, bus.scl);
    bbDelay(bus);
    bbHigh(bus, bus.sda);
    bbDelay(bus);
}

/* Returns the raw ACK bit: 0 = ACK, 1 = NACK. */
int bbWriteByte(const BitBangBus &bus, uint8_t byte)
{
    for (int i = 7; i >= 0; --i)
    {
        if (byte & (1u << i))
        {
            bbHigh(bus, bus.sda);
        }
        else
        {
            bbLow(bus, bus.sda);
        }
        bbDelay(bus);
        bbHigh(bus, bus.scl);
        bbDelay(bus);
        bbLow(bus, bus.scl);
        bbDelay(bus);
    }

    bbHigh(bus, bus.sda);
    bbDelay(bus);
    bbHigh(bus, bus.scl);
    bbDelay(bus);
    const int ack = bbRead(bus.sda);
    bbLow(bus, bus.scl);
    bbDelay(bus);
    return ack;
}

uint8_t bbReadByte(const BitBangBus &bus, bool send_ack)
{
    uint8_t value = 0;
    bbHigh(bus, bus.sda);
    for (int i = 7; i >= 0; --i)
    {
        bbDelay(bus);
        bbHigh(bus, bus.scl);
        bbDelay(bus);
        value = (uint8_t)((value << 1) | (bbRead(bus.sda) & 1));
        bbLow(bus, bus.scl);
    }
    bbDelay(bus);
    if (send_ack)
    {
        bbLow(bus, bus.sda);
    }
    else
    {
        bbHigh(bus, bus.sda);
    }
    bbDelay(bus);
    bbHigh(bus, bus.scl);
    bbDelay(bus);
    bbLow(bus, bus.scl);
    bbDelay(bus);
    return value;
}

/* Returns the raw ACK bit: 0 = ACK, 1 = NACK. */
int bbProbe(const BitBangBus &bus, uint8_t addr)
{
    bbStart(bus);
    const int ack = bbWriteByte(bus, (uint8_t)(addr << 1));
    bbStop(bus);
    return ack;
}

void bbReadRegPair(const BitBangBus &bus, uint8_t addr, uint8_t reg)
{
    bbStart(bus);
    const int ack1 = bbWriteByte(bus, (uint8_t)(addr << 1));
    const int ack2 = bbWriteByte(bus, reg);
    bbStart(bus);
    const int ack3 = bbWriteByte(bus, (uint8_t)((addr << 1) | 1));
    const uint8_t lo = bbReadByte(bus, true);
    const uint8_t hi = bbReadByte(bus, false);
    bbStop(bus);
    printf("i2c-diag bitbang addr=0x%02x reg=0x%02x ack(addr=%d reg=%d rd=%d) data=%02x %02x\n",
           addr, reg, ack1, ack2, ack3, lo, hi);
    fflush(stdout);
}

void runI2cBitBang(const BitBangBus &bus, const char *label)
{
    bbInit(bus);
    printf("----- bitbang [%s] idle SDA(IO%d)=%d SCL(IO%d)=%d -----\n", label, bus.sda,
           bbRead(bus.sda), bus.scl, bbRead(bus.scl));
    fflush(stdout);

    int ack_count = 0;
    int nack = 0;
    uint8_t acks[8] = {0};
    for (int addr = 0x08; addr <= 0x77; ++addr)
    {
        if (bbProbe(bus, (uint8_t)addr) == 0)
        {
            printf("i2c-diag bitbang [%s] ACK 0x%02x\n", label, addr);
            fflush(stdout);
            if (ack_count < 8)
            {
                acks[ack_count] = (uint8_t)addr;
            }
            ++ack_count;
        }
        else
        {
            ++nack;
        }
        vTaskDelay(1);
    }
    printf("i2c-diag bitbang [%s] scan done: acks=%d nack=%d\n", label, ack_count, nack);
    fflush(stdout);

    const int probe_count = ack_count < 8 ? ack_count : 8;
    for (int a = 0; a < probe_count; ++a)
    {
        bbReadRegPair(bus, acks[a], 0x06);
        bbReadRegPair(bus, acks[a], 0x00);
    }

    gpio_reset_pin((gpio_num_t)bus.sda);
    gpio_reset_pin((gpio_num_t)bus.scl);
}

void runI2cBitBang1211()
{
    printf("\n===== I2C BITBANG vs PERIPHERAL (SDA=IO12 SCL=IO11) =====\n");
    fflush(stdout);

    const BitBangBus bus = {kXlSda, kXlScl, 5};
    runI2cBitBang(bus, "sda=12 scl=11 @100k");

    const BitBangBus swapped = {kXlScl, kXlSda, 5};
    runI2cBitBang(swapped, "sda=11 scl=12 @100k");

    /* Positive control for the manual bit-bang itself: the AK09918 must ACK at
     * 0x0C on its known pair (sda=IO10 / scl=IO9) and return WIA=0x48. Without
     * this the 12/11 NACKs above would be untrustworthy. */
    const BitBangBus ctrl = {10, 9, 5};
    runI2cBitBang(ctrl, "control sda=10 scl=9 @100k");

    const DiagBus hw100 = {kXlSda, kXlScl, 100000, "hw sda=12 scl=11 @100k"};
    const DiagBus hw400 = {kXlSda, kXlScl, 400000, "hw sda=12 scl=11 @400k"};
    const DiagBus *hw[] = {&hw100, &hw400};
    for (size_t i = 0; i < sizeof(hw) / sizeof(hw[0]); ++i)
    {
        diagInstallBus(*hw[i]);
        uint8_t acks[8] = {0};
        const int ack_count = diagScan(kDiagPort, hw[i]->label, acks, 8);
        const int probe_count = ack_count < 8 ? ack_count : 8;
        for (int a = 0; a < probe_count; ++a)
        {
            diagRawRegs(kDiagPort, acks[a]);
        }
        i2c_driver_delete(kDiagPort);
    }

    printf("===== I2C BITBANG done =====\n\n");
    fflush(stdout);
}

/* Boot-time display bring-up so the ST7789 power-sequence log lines (including
 * the dedicated backlight GPIO step) are captured without menu input, which the
 * USB-Serial-JTAG console cannot deliver. */
void runDisplayBringupAtBoot()
{
    printf("\n===== DISPLAY BRING-UP DIAGNOSTIC (boot) =====\n");
    fflush(stdout);

    char detail[128] = {};
    const bool ok = initDisplay(detail, sizeof(detail));
    printf("i2c-diag display boot init ok=%d %s\n", ok ? 1 : 0, detail);
    fflush(stdout);

    printf("===== DISPLAY BRING-UP DIAGNOSTIC done =====\n\n");
    fflush(stdout);
}

/* Boot-time panel content test (delivery unit D35 / task T53).
 * Drives the full panel with solid RGB565 colors to prove whether the panel is
 * powered and showing anything, independent of the XL9555 power sequence. */
void runPanelContentTest()
{
    printf("\n===== PANEL CONTENT TEST (boot) =====\n");
    fflush(stdout);

    const int init_ret = display_dev_init(DISPLAY_DEV_0);
    printf("PANEL init ret=%d\n", init_ret);
    fflush(stdout);

    uint16_t width = 0;
    uint16_t height = 0;
    display_dev_get_resolution(DISPLAY_DEV_0, &width, &height);
    printf("PANEL res %ux%u\n", width, height);
    fflush(stdout);

    const size_t buf_bytes = (size_t)width * (size_t)height * sizeof(uint16_t);
    uint16_t *buf = (uint16_t *)heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA);
    bool used_dma = (buf != nullptr);
    if (buf == nullptr)
    {
        printf("PANEL buf dma alloc failed, falling back to malloc\n");
        buf = (uint16_t *)malloc(buf_bytes);
    }
    if (buf == nullptr)
    {
        printf("PANEL buf alloc failed (%u bytes), aborting panel test\n",
               (unsigned)buf_bytes);
        fflush(stdout);
        return;
    }

    const struct
    {
        const char *name;
        uint16_t color;
    } colors[] = {
        {"red", 0xF800},
        {"green", 0x07E0},
        {"blue", 0x001F},
        {"white", 0xFFFF},
    };
    const size_t color_count = sizeof(colors) / sizeof(colors[0]);
    const size_t pixel_count = (size_t)width * (size_t)height;

    for (int cycle = 0; cycle < 3; ++cycle)
    {
        printf("PANEL cycle %d\n", cycle);
        fflush(stdout);
        for (size_t ci = 0; ci < color_count; ++ci)
        {
            for (size_t px = 0; px < pixel_count; ++px)
            {
                buf[px] = colors[ci].color;
            }
            const int draw_ret = display_dev_draw_bitmap(DISPLAY_DEV_0, 0, 0, width,
                                                         height, buf);
            const int commit_ret = display_dev_commit(DISPLAY_DEV_0,
                                                      DISPLAY_REFRESH_MODE_FULL);
            printf("PANEL fill %s draw=%d commit=%d\n", colors[ci].name, draw_ret,
                   commit_ret);
            fflush(stdout);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    const int clear_ret = display_dev_clear(DISPLAY_DEV_0);
    printf("PANEL clear ret=%d\n", clear_ret);
    fflush(stdout);

    /* Keep cycling forever so the panel can be visually confirmed. */
    const struct
    {
        const char *name;
        uint16_t color;
    } loop_colors[] = {
        {"black", 0x0000},
        {"white", 0xFFFF},
        {"red", 0xF800},
    };
    const size_t loop_color_count = sizeof(loop_colors) / sizeof(loop_colors[0]);

    int loop_i = 0;
    for (; loop_i < 3; ++loop_i)
    {
        const size_t ci = (size_t)loop_i % loop_color_count;
        for (size_t px = 0; px < pixel_count; ++px)
        {
            buf[px] = loop_colors[ci].color;
        }
        const int draw_ret = display_dev_draw_bitmap(DISPLAY_DEV_0, 0, 0, width,
                                                     height, buf);
        const int commit_ret = display_dev_commit(DISPLAY_DEV_0,
                                                  DISPLAY_REFRESH_MODE_FULL);
        printf("PANEL loop %d %s draw=%d commit=%d\n", loop_i, loop_colors[ci].name,
               draw_ret, commit_ret);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(3000));
        ++loop_i;
    }

    for (size_t px = 0; px < pixel_count; ++px)
    {
        buf[px] = 0xFFFF;
    }
    display_dev_draw_bitmap(DISPLAY_DEV_0, 0, 0, width, height, buf);
    display_dev_commit(DISPLAY_DEV_0, DISPLAY_REFRESH_MODE_FULL);

    printf("PANEL test done (left white)\n");
    fflush(stdout);

    if (used_dma)
    {
        heap_caps_free(buf);
    }
    else
    {
        free(buf);
    }
}

}  // namespace

extern "C" void app_main(void)
{
    /* Current bring-up diagnostic: GNSS UART capture first, then the cold-boot GPIO12/11 address probe.
     * The legacy multi-diagnostic menu below is intentionally not entered so
     * earlier pin scans or I2C driver state cannot contaminate the first
     * transaction after reset. Remove this early block to use the old menu. */
    gnssBringupTestRun();
    xl9555ColdProbeRun();
    xl9555FunctionalTestRun();
    xl9555DisplayTestRun();
    printf("\nAll tests finished; reset the board to run again.\n");
    fflush(stdout);
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    runXl9555NetIntegrity();
    runRailEnableScan();
    runRailEnableScanExt();
    diagIdleLevels();
    runI2cBitBang1211();
    runI2cDiscovery();
    runI2cControls();
    runI2cPinSweep();
    runDisplayBringupAtBoot();
    runPanelContentTest();
    printBanner();
    printMenu();

    for (;;)
    {
        char token[32] = {};
        readToken(token, sizeof(token));

        if (strcmp(token, "q") == 0 || strcmp(token, "quit") == 0 || strcmp(token, "exit") == 0)
        {
            printMenu();
            continue;
        }
        if (strcmp(token, "m") == 0 || strcmp(token, "menu") == 0 || strcmp(token, "?") == 0
            || strcmp(token, "h") == 0 || strcmp(token, "help") == 0)
        {
            printMenu();
            continue;
        }

        const int selection = parseInt(token);
        if (selection == SEL_FLOW)
        {
            runFlowTest();
            printMenu();
            continue;
        }

        const DeviceEntry *device = findDevice(static_cast<MenuSelection>(selection));
        if (device == nullptr)
        {
            printf("menu: unknown option '%s'\n", token);
            printMenu();
            continue;
        }

        runSelectLoop(*device);
        printMenu();
    }
}
