/* Focused ADC_BAT bring-up check for the board where ADC_BAT is wired to IO2.
 *
 * An ADC1 channel scan found the divider signal on IO2 (ADC1_CH1, ~362 mV)
 * while IO1 (ADC1_CH0) only read leakage. The original IO46 wire is
 * disconnected and IO46 is not sampled.
 *
 * Schematic: VBAT -- R42 100k -- ADC_BAT -- R46 10k -- GND, with C28 (104)
 * from ADC_BAT to GND. The divider ratio is (100k + 10k) / 10k = 11, so
 * powerReadBattery() should report battery_mv = channel_mv * 11.
 *
 * This exercises the public power BSP API only: powerInit() resolves the
 * configured pin to an ADC1 channel, then repeated powerReadBattery() calls
 * report the averaged raw code, calibrated pin voltage and converted pack
 * voltage. */

#include <climits>
#include <cstdint>
#include <cstdio>

#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "power.h"
extern "C" {
#include "power/power_cfg.h"
}

extern "C" void powerAdcBringupTestRun(void)
{
    constexpr int kSampleCount = 20;
    constexpr int kSamplePeriodMs = 500;
    constexpr int kSettleMs = 200;

    printf("\n===== ADC_BAT / POWER BRING-UP TEST =====\n");

    const PowerAttribute_t *attr = get_power_attr_by_id(POWER_ATTR_ID_DEFAULT);
    if (attr == nullptr)
    {
        printf("POWER_ADC_RESULT: pass=0 reason=missing_power_config\n");
        printf("===== ADC_BAT / POWER TEST DONE =====\n");
        fflush(stdout);
        return;
    }

    printf("config: battery_adc_pin=IO%d charge_status_pin=IO%d divider=%d/%d\n",
           attr->battery_adc_pin, attr->charge_status_pin, attr->battery_divider_num,
           attr->battery_divider_den);

    adc_unit_t unit = ADC_UNIT_1;
    adc_channel_t channel = ADC_CHANNEL_0;
    const esp_err_t map_ret = adc_oneshot_io_to_channel(attr->battery_adc_pin, &unit, &channel);
    printf("pin_map: adc_oneshot_io_to_channel(IO%d) ret=%d unit=%d channel=%d\n",
           attr->battery_adc_pin, static_cast<int>(map_ret), static_cast<int>(unit),
           static_cast<int>(channel));

    const int init_ret = powerInit();
    printf("powerInit=%d powerIsReady=%d\n", init_ret, powerIsReady());

    int charge_level = -1;
    const int charge_ret = powerReadChargeStatus(&charge_level);
    printf("charge_status: ret=%d level=%d\n", charge_ret, charge_level);

    if (init_ret != POWER_OK || !powerIsReady())
    {
        BatteryReading failed_reading = {};
        const int read_ret = powerReadBattery(&failed_reading);
        printf("POWER_ADC_RESULT: pass=0 init=%d ready=%d read_ret=%d raw=%d channel_mv=%d\n",
               init_ret, powerIsReady(), read_ret, failed_reading.raw,
               failed_reading.channel_mv);
        printf("===== ADC_BAT / POWER TEST DONE =====\n");
        fflush(stdout);
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(kSettleMs));

    int ok_count = 0;
    int valid_count = 0;
    int raw_min = INT_MAX;
    int raw_max = INT_MIN;
    int mv_min = INT_MAX;
    int mv_max = INT_MIN;
    int batt_min = INT_MAX;
    int batt_max = INT_MIN;
    int raw_sum = 0;
    int mv_sum = 0;
    int batt_sum = 0;

    for (int i = 0; i < kSampleCount; ++i)
    {
        BatteryReading reading = {};
        const int read_ret = powerReadBattery(&reading);
        printf("power_sample[%02d]: ret=%d raw=%d channel_mv=%d battery_mv=%d valid=%u\n",
               i, read_ret, reading.raw, reading.channel_mv, reading.battery_mv,
               static_cast<unsigned>(reading.battery_valid));
        fflush(stdout);

        if (read_ret == POWER_OK)
        {
            ++ok_count;
            raw_sum += reading.raw;
            mv_sum += reading.channel_mv;
            if (reading.raw < raw_min) raw_min = reading.raw;
            if (reading.raw > raw_max) raw_max = reading.raw;
            if (reading.channel_mv < mv_min) mv_min = reading.channel_mv;
            if (reading.channel_mv > mv_max) mv_max = reading.channel_mv;
            if (reading.battery_valid)
            {
                ++valid_count;
                batt_sum += reading.battery_mv;
                if (reading.battery_mv < batt_min) batt_min = reading.battery_mv;
                if (reading.battery_mv > batt_max) batt_max = reading.battery_mv;
            }
        }

        if (i + 1 < kSampleCount)
        {
            vTaskDelay(pdMS_TO_TICKS(kSamplePeriodMs));
        }
    }

    const int pass = (ok_count == kSampleCount && valid_count == kSampleCount) ? 1 : 0;
    if (ok_count > 0 && valid_count > 0)
    {
        printf("POWER_ADC_RESULT: pass=%d init=%d ready=%d samples_ok=%d/%d "
               "raw[min=%d max=%d avg=%d] channel_mv[min=%d max=%d avg=%d] "
               "battery_mv[min=%d max=%d avg=%d] battery_valid_samples=%d/%d\n",
               pass, init_ret, powerIsReady(), ok_count, kSampleCount, raw_min, raw_max,
               raw_sum / ok_count, mv_min, mv_max, mv_sum / ok_count, batt_min, batt_max,
               batt_sum / valid_count, valid_count, kSampleCount);
    }
    else
    {
        printf("POWER_ADC_RESULT: pass=0 init=%d ready=%d samples_ok=%d/%d "
               "battery_valid_samples=%d/%d\n",
               init_ret, powerIsReady(), ok_count, kSampleCount, valid_count, kSampleCount);
    }
    printf("===== ADC_BAT / POWER TEST DONE =====\n");
    fflush(stdout);
}
