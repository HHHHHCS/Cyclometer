/* Minimal cold-boot XL9555 address probe for the confirmed SDA=IO12 / SCL=IO11 net.
 *
 * This file deliberately does not use the BSP I2C driver, the legacy ESP-IDF
 * I2C driver, or any other peripheral. It only bit-bangs the two GPIOs so the
 * first I2C transaction after reset cannot be affected by earlier diagnostics
 * or a stale GPIO-matrix route.
 *
 * Output is ASCII only and ends with explicit ACK/NACK results. If an ACK is
 * seen, the address is printed and the scan summary counts it.
 */

#include <cstdint>
#include <cstdio>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{

constexpr int kSdaPin = 12;
constexpr int kSclPin = 11;

int sdaLevel()
{
    return gpio_get_level(static_cast<gpio_num_t>(kSdaPin));
}

int sclLevel()
{
    return gpio_get_level(static_cast<gpio_num_t>(kSclPin));
}

void sdaDrive(int level)
{
    gpio_set_level(static_cast<gpio_num_t>(kSdaPin), level);
}

void sclDrive(int level)
{
    gpio_set_level(static_cast<gpio_num_t>(kSclPin), level);
}

void delayUs(uint32_t us)
{
    esp_rom_delay_us(us);
}

/* Both lines are open-drain: writing 1 releases the pin and lets the pull-up
 * bring it high; writing 0 actively pulls it low. */
bool configureLines(bool internalPullup)
{
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << kSdaPin) | (1ULL << kSclPin);
    cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    cfg.pull_up_en = internalPullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;

    const esp_err_t err = gpio_config(&cfg);
    printf("GPIO config mode=INPUT_OUTPUT_OD internal_pullup=%d err=%s(%d)\n",
           internalPullup ? 1 : 0, esp_err_to_name(err), static_cast<int>(err));
    return err == ESP_OK;
}

/* Release the pin from a driven-low state and count approximate microseconds
 * until the input buffer reads high. This is a rough RC-rise indicator, not
 * a calibrated oscilloscope measurement. */
int measureRiseUs(int pin, uint32_t timeoutUs)
{
    gpio_set_level(static_cast<gpio_num_t>(pin), 0);
    delayUs(100);
    gpio_set_level(static_cast<gpio_num_t>(pin), 1);

    uint32_t waited = 0;
    while (gpio_get_level(static_cast<gpio_num_t>(pin)) == 0 && waited < timeoutUs)
    {
        delayUs(1);
        ++waited;
    }
    return (gpio_get_level(static_cast<gpio_num_t>(pin)) != 0)
               ? static_cast<int>(waited)
               : -1;
}

int waitSclHighUs(uint32_t timeoutUs)
{
    uint32_t waited = 0;
    while (sclLevel() == 0 && waited < timeoutUs)
    {
        delayUs(1);
        ++waited;
    }
    return (sclLevel() != 0) ? static_cast<int>(waited) : -1;
}

void printLevels(const char *where)
{
    printf("LEVELS %s: SDA(IO%d)=%d SCL(IO%d)=%d\n", where, kSdaPin, sdaLevel(),
           kSclPin, sclLevel());
    fflush(stdout);
}

void runDcAndRiseDiagnostics()
{
    printf("\n===== XL9555 COLD PROBE: DC / PULL-UP CHECK (SDA=IO12 SCL=IO11) =====\n");
    fflush(stdout);

    /* internal pull-ups disabled: lets us see whether external pull-ups bring
     * the lines high on their own. */
    configureLines(false);
    sdaDrive(1);
    sclDrive(1);
    delayUs(500);
    printLevels("internal_pullup_off");

    const int sclRiseExternalOnly = measureRiseUs(kSclPin, 100000);
    sclDrive(0);
    delayUs(100);
    const int sdaRiseExternalOnly = measureRiseUs(kSdaPin, 100000);
    sclDrive(1);
    sdaDrive(1);
    delayUs(500);
    printf("RISE internal_pullup_off: SCL=%dus SDA=%dus (-1=not high within 100ms)\n",
           sclRiseExternalOnly, sdaRiseExternalOnly);
    fflush(stdout);

    configureLines(true);
    sdaDrive(1);
    sclDrive(1);
    delayUs(500);
    printLevels("internal_pullup_on");

    const int sclRiseWithInternal = measureRiseUs(kSclPin, 100000);
    sclDrive(0);
    delayUs(100);
    const int sdaRiseWithInternal = measureRiseUs(kSdaPin, 100000);
    sclDrive(1);
    sdaDrive(1);
    delayUs(500);
    printf("RISE internal_pullup_on:  SCL=%dus SDA=%dus (-1=not high within 100ms)\n",
           sclRiseWithInternal, sdaRiseWithInternal);
    fflush(stdout);
}

/* Send up to nine SCL pulses and a STOP so any slave left mid-byte releases
 * SDA before the address probe starts. */
void recoverBus(uint32_t halfPeriodUs)
{
    printf("\n===== BUS RECOVERY (9 clocks + STOP, half_period_us=%u) =====\n",
           static_cast<unsigned>(halfPeriodUs));
    sdaDrive(1);
    sclDrive(1);
    delayUs(halfPeriodUs);
    printLevels("before_recovery");

    for (int i = 0; i < 9; ++i)
    {
        sclDrive(0);
        delayUs(halfPeriodUs);
        sclDrive(1);
        (void)waitSclHighUs(halfPeriodUs * 4U + 1000U);
        delayUs(halfPeriodUs);
    }

    /* STOP: bring SCL low first, pull SDA low while SCL is low, then release
     * SCL high before releasing SDA high. */
    sclDrive(0);
    delayUs(halfPeriodUs);
    sdaDrive(0);
    delayUs(halfPeriodUs);
    sclDrive(1);
    (void)waitSclHighUs(halfPeriodUs * 4U + 1000U);
    delayUs(halfPeriodUs);
    sdaDrive(1);
    delayUs(halfPeriodUs);
    printLevels("after_recovery");
    fflush(stdout);
}

struct ProbeResult
{
    bool ack;
    bool idleHigh;
    int sclReleaseFailures;
};

/* START, one address byte (7-bit address + W), ACK slot, STOP.
 * verbose prints every transmitted bit and the levels sampled on the bus. */
ProbeResult probeAddress(uint8_t address7, uint32_t halfPeriodUs, bool verbose)
{
    ProbeResult result = {false, true, 0};

    sdaDrive(1);
    sclDrive(1);
    delayUs(halfPeriodUs);
    if (sdaLevel() == 0 || sclLevel() == 0)
    {
        result.idleHigh = false;
        if (verbose)
        {
            printf("  ABORT addr=0x%02x: bus not idle before START (SDA=%d SCL=%d)\n",
                   static_cast<unsigned>(address7), sdaLevel(), sclLevel());
        }
        return result;
    }

    /* START: SDA falls while SCL is high, then SCL falls. */
    sdaDrive(0);
    delayUs(halfPeriodUs);
    sclDrive(0);
    delayUs(halfPeriodUs);

    const uint8_t addressByte = static_cast<uint8_t>((address7 << 1) | 0U);
    if (verbose)
    {
        printf("\n--- DETAILED ADDRESS PROBE addr=0x%02x write_byte=0x%02x half_period=%uus approx=%uHz ---\n",
               static_cast<unsigned>(address7), static_cast<unsigned>(addressByte),
               static_cast<unsigned>(halfPeriodUs),
               static_cast<unsigned>(500000U / halfPeriodUs));
        fflush(stdout);
    }

    for (int bit = 7; bit >= 0; --bit)
    {
        const int value = (addressByte >> bit) & 1;
        if (value != 0)
        {
            sdaDrive(1);
        }
        else
        {
            sdaDrive(0);
        }

        delayUs(halfPeriodUs);
        const int sdaSetup = sdaLevel();

        sclDrive(1);
        const int sclRiseUs = waitSclHighUs(halfPeriodUs * 4U + 1000U);
        if (sclRiseUs < 0)
        {
            ++result.sclReleaseFailures;
        }
        delayUs(halfPeriodUs);
        const int sdaSeen = sdaLevel();
        const int sclSeen = sclLevel();

        if (verbose)
        {
            printf("  bit%d tx=%d sda_setup=%d scl_rise=%dus sda_sample=%d scl_sample=%d\n",
                   bit, value, sdaSetup, sclRiseUs, sdaSeen, sclSeen);
            fflush(stdout);
        }

        sclDrive(0);
        delayUs(halfPeriodUs);
    }

    /* ACK slot: release SDA, release SCL, sample SDA while SCL is high. */
    sdaDrive(1);
    delayUs(halfPeriodUs);
    sclDrive(1);
    const int ackSclRiseUs = waitSclHighUs(halfPeriodUs * 4U + 1000U);
    if (ackSclRiseUs < 0)
    {
        ++result.sclReleaseFailures;
    }
    delayUs(halfPeriodUs);
    const int ackSda = sdaLevel();
    const int ackScl = sclLevel();
    result.ack = (ackSda == 0 && ackScl != 0 && result.sclReleaseFailures == 0);

    if (verbose)
    {
        printf("  ACK slot: SDA=%d (%s) SCL=%d scl_rise=%dus\n", ackSda,
               ackSda == 0 ? "ACK" : "NACK", ackScl, ackSclRiseUs);
        fflush(stdout);
    }

    sclDrive(0);
    delayUs(halfPeriodUs);

    /* STOP: master pulls SDA low, releases SCL, then releases SDA. */
    sdaDrive(0);
    delayUs(halfPeriodUs);
    sclDrive(1);
    (void)waitSclHighUs(halfPeriodUs * 4U + 1000U);
    delayUs(halfPeriodUs);
    sdaDrive(1);
    delayUs(halfPeriodUs);

    if (verbose)
    {
        printf("  STOP released: SDA=%d SCL=%d\n", sdaLevel(), sclLevel());
        fflush(stdout);
    }
    return result;
}

void scanRange(uint8_t firstAddress,
               uint8_t lastAddress,
               uint32_t halfPeriodUs,
               const char *label)
{
    printf("\n===== BIT-BANG SCAN %s: addr=0x%02x..0x%02x half_period_us=%u approx_hz=%u =====\n",
           label, static_cast<unsigned>(firstAddress), static_cast<unsigned>(lastAddress),
           static_cast<unsigned>(halfPeriodUs),
           static_cast<unsigned>(500000U / halfPeriodUs));
    fflush(stdout);

    int acks = 0;
    int sclFailures = 0;
    int idleFailures = 0;
    for (int address = firstAddress; address <= lastAddress; ++address)
    {
        const ProbeResult result =
            probeAddress(static_cast<uint8_t>(address), halfPeriodUs, false);
        if (!result.idleHigh)
        {
            ++idleFailures;
        }
        if (result.sclReleaseFailures > 0)
        {
            ++sclFailures;
        }
        if (result.ack)
        {
            printf("  ACK addr=0x%02x (write byte=0x%02x)\n",
                   static_cast<unsigned>(address), static_cast<unsigned>(address << 1));
            fflush(stdout);
            ++acks;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    printf("SCAN %s summary: addresses=%d ack=%d idle_failures=%d scl_release_failures=%d\n",
           label, (lastAddress - firstAddress + 1), acks, idleFailures, sclFailures);
    fflush(stdout);
}

} // namespace

extern "C" void xl9555ColdProbeRun(void)
{
    printf("\n\n##### XL9555 COLD BOOT PROBE ONLY (no BSP / no legacy I2C driver) #####\n");
    printf("Pins: SDA=GPIO%d SCL=GPIO%d target7bit=0x20..0x27 write_byte=0x40..0x4e\n",
           kSdaPin, kSclPin);
    fflush(stdout);

    runDcAndRiseDiagnostics();
    configureLines(true);
    sdaDrive(1);
    sclDrive(1);
    delayUs(1000);
    recoverBus(500);

    /* First one transaction is fully decoded in the log. */
    const ProbeResult detail = probeAddress(0x20, 500, true);
    vTaskDelay(pdMS_TO_TICKS(10));
    printf("DETAIL RESULT: addr=0x20 ack=%d idle_high=%d scl_release_failures=%d\n",
           detail.ack ? 1 : 0, detail.idleHigh ? 1 : 0, detail.sclReleaseFailures);
    fflush(stdout);

    /* 1 kHz is the slowest and most tolerant setting; scan the whole 7-bit
     * address range so a mis-strapped A0/A1/A2 address would still be found. */
    scanRange(0x08, 0x77, 500, "1kHz_full");
    scanRange(0x20, 0x27, 50, "10kHz_xl_window");
    scanRange(0x20, 0x27, 5, "100kHz_xl_window");

    configureLines(true);
    sdaDrive(1);
    sclDrive(1);
    delayUs(500);
    printLevels("end");
    printf("##### XL9555 COLD BOOT PROBE DONE; reset board to run again #####\n");
    fflush(stdout);
}

/* -------------------------------------------------------------------------
 * XL9555 "is the chip alive" test -- no I2C involved at all.
 *
 * 1. INT# monitor. The expander asserts its open-drain /INT whenever an input
 *    pin differs from the input-port register. P00..P05 are the six keys, so
 *    pressing any key must pull IO13 low while the chip core is alive. This
 *    path does not use the I2C interface, so it separates "chip is dead" from
 *    "chip is alive but its I2C interface does not answer".
 * 2. Level holds. Drive SDA / SCL low one at a time for several seconds so a
 *    multimeter can confirm the ESP32 really pulls the bus near 0 V and that
 *    the released level is the 3.3 V rail.
 *
 * Output is deliberately sparse so the USB-Serial-JTAG FIFO cannot fill up and
 * stall the monitor while nobody is reading the port: INT# is sampled every
 * 20 ms in every phase, but only level changes and a 10 s heartbeat are
 * printed. The cumulative counters keep a key press visible even when it
 * happened while no terminal was attached.
 * ------------------------------------------------------------------------- */

namespace
{

constexpr int kIntPin = 13;

uint32_t g_intSamples = 0;
uint32_t g_intLowSamples = 0;
uint32_t g_intEvents = 0;
int g_intLast = 1;
bool g_intChanged = false;

int intLevel()
{
    return gpio_get_level(static_cast<gpio_num_t>(kIntPin));
}

/* Sample INT# once and update the cumulative counters. */
int pollInt()
{
    const int now = intLevel();
    ++g_intSamples;
    if (now == 0)
    {
        ++g_intLowSamples;
    }
    g_intChanged = (now != g_intLast);
    if (g_intChanged)
    {
        ++g_intEvents;
        g_intLast = now;
    }
    return now;
}

void printIntCounters(const char *where)
{
    printf("INT# %s: level=%d samples=%u low_samples=%u events=%u\n", where, g_intLast,
           static_cast<unsigned>(g_intSamples), static_cast<unsigned>(g_intLowSamples),
           static_cast<unsigned>(g_intEvents));
    fflush(stdout);
}

void configureIntPin()
{
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << kIntPin);
    cfg.mode = GPIO_MODE_INPUT;
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    const esp_err_t err = gpio_config(&cfg);
    printf("INT pin IO%d configured as input with pull-up, err=%s(%d)\n", kIntPin,
           esp_err_to_name(err), static_cast<int>(err));
    fflush(stdout);
}

/* Poll INT# for durationMs, printing only level changes and a heartbeat. */
void monitorInt(uint32_t durationMs)
{
    printf("\n===== INT# MONITOR (IO%d) for %u ms =====\n", kIntPin,
           static_cast<unsigned>(durationMs));
    printf("Expected: 1 = idle (R23 4.7k pull-up), 0 = asserted by the expander.\n");
    printf("Press KEY0..KEY5 (P00..P05) now: each press must pull INT# low.\n");
    fflush(stdout);

    uint32_t elapsedMs = 0;
    uint32_t nextHeartbeatMs = 10000;
    while (elapsedMs < durationMs)
    {
        vTaskDelay(pdMS_TO_TICKS(20));
        elapsedMs += 20;
        const int now = pollInt();
        if (g_intChanged)
        {
            printf("INT# -> %d  t=%ums (events=%u low_samples=%u)\n", now,
                   static_cast<unsigned>(elapsedMs), static_cast<unsigned>(g_intEvents),
                   static_cast<unsigned>(g_intLowSamples));
            fflush(stdout);
        }
        if (elapsedMs >= nextHeartbeatMs)
        {
            printIntCounters("heartbeat");
            nextHeartbeatMs += 10000;
        }
    }
    printIntCounters("window done");
}

/* Hold SDA / SCL in a fixed state so the levels can be measured externally.
 * INT# keeps being sampled during the hold. */
void holdLevels(const char *label, bool sdaLow, bool sclLow, uint32_t seconds)
{
    sdaDrive(sdaLow ? 0 : 1);
    sclDrive(sclLow ? 0 : 1);
    printf("\nHOLD [%s] SDA=%s SCL=%s for %u s -- measure the pin voltages now\n",
           label, sdaLow ? "LOW" : "HIGH", sclLow ? "LOW" : "HIGH",
           static_cast<unsigned>(seconds));
    fflush(stdout);

    const uint32_t totalMs = seconds * 1000U;
    uint32_t elapsedMs = 0;
    while (elapsedMs < totalMs)
    {
        vTaskDelay(pdMS_TO_TICKS(20));
        elapsedMs += 20;
        const int now = pollInt();
        if (g_intChanged)
        {
            printf("  INT# -> %d during hold [%s]\n", now, label);
            fflush(stdout);
        }
    }
    printf("  hold [%s] done: readback SDA=%d SCL=%d\n", label, sdaLevel(), sclLevel());
    fflush(stdout);
}

void runLevelHolds()
{
    printf("\n===== LEVEL HOLDS (multimeter check) =====\n");
    printf("Expected: driven low < 0.1 V, released high about 3.3 V.\n");
    fflush(stdout);

    holdLevels("both released", false, false, 4);
    holdLevels("SDA low, SCL high", true, false, 8);
    holdLevels("both released", false, false, 4);
    holdLevels("SCL low, SDA high", false, true, 8);
    holdLevels("both low", true, true, 8);
    holdLevels("both released", false, false, 4);

    sdaDrive(1);
    sclDrive(1);
}

} // namespace

extern "C" void xl9555AliveTestRun(void)
{
    printf("\n\n##### XL9555 ALIVE TEST (no I2C) #####\n");
    fflush(stdout);

    configureIntPin();
    g_intLast = intLevel();
    printf("Idle levels: INT(IO%d)=%d SDA(IO%d)=%d SCL(IO%d)=%d\n", kIntPin, g_intLast,
           kSdaPin, sdaLevel(), kSclPin, sclLevel());
    fflush(stdout);

    for (int cycle = 0;; ++cycle)
    {
        printf("\n########## ALIVE TEST CYCLE %d ##########\n", cycle);
        fflush(stdout);
        monitorInt(30000);
        runLevelHolds();
        printIntCounters("cycle end");
    }
}
