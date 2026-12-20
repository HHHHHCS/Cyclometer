/* Focused GNSS bring-up test for the current board (UART1 tx=IO16 rx=IO15,
 * PPS=IO17, 115200 8N1 through the real BSP driver).
 *
 * Evidence collected before/without touching the module:
 *   - Idle line state on the module TX (IO15), ESP TX (IO16) and PPS (IO17)
 *     using internal pull-up vs pull-down reads (driven high vs floating).
 *   - PPS activity over ~1.2 s.
 * Then the real BSP init is used and raw bytes are read from the UART for 8 s:
 * bytes, lines, NMEA checksum-valid/invalid sentences, distinct sentence types,
 * sample sentences and the latest GGA/RMC fix snapshot.
 * If no checksum-valid NMEA arrives at 115200, the same installed UART is
 * retried at other common GNSS baud rates to tell "silent module" apart from
 * "baud mismatch". The UART is restored to the configured 115200 at the end.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "sensors.h"

namespace
{

constexpr int kUartTxPin = 16;   /* ESP32 output -> GNSS RX */
constexpr int kUartRxPin = 15;   /* ESP32 input  <- GNSS TX */
constexpr int kPpsPin = 17;

constexpr size_t kLineMax = 512;
constexpr size_t kSampleMax = 8;
constexpr size_t kSampleLen = 200;
constexpr int kTypeMax = 16;

struct LineState
{
    int up;
    int down;
};

struct CaptureStats
{
    uint32_t bytes;
    uint32_t lines;
    uint32_t nmea_lines;
    uint32_t checksum_ok;
    uint32_t checksum_bad;
    uint32_t non_nmea;
    uint32_t overflows;
    uint32_t pps_edges;
    int pps_samples;
    int pps_high;
    char types[kTypeMax][8];
    int type_count;
    char samples[kSampleMax][kSampleLen];
    int sample_count;
    bool have_gga;
    int gga_quality;
    int gga_sats;
    char last_gga[kSampleLen];
    bool have_rmc;
    char rmc_status;
    char last_rmc[kSampleLen];
    bool have_txt;
    char last_txt[kSampleLen];
    int gsv_count;
    char gsv_talker[8][3];
    int gsv_total[8];
};

/* The Arduino/ESP-IDF main task stack is small; keep the multi-kilobyte stats
 * and line buffers out of it. The test is single-threaded. */
CaptureStats g_capture;

LineState readLineState(int pin)
{
    LineState state = {0, 0};
    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);

    gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);
    vTaskDelay(pdMS_TO_TICKS(5));
    state.up = gpio_get_level((gpio_num_t)pin);

    gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLDOWN_ONLY);
    vTaskDelay(pdMS_TO_TICKS(5));
    state.down = gpio_get_level((gpio_num_t)pin);

    gpio_reset_pin((gpio_num_t)pin);
    return state;
}

const char *describeLine(const LineState &s)
{
    if (s.up == 1 && s.down == 1)
    {
        return "driven HIGH externally";
    }
    if (s.up == 0 && s.down == 0)
    {
        return "driven LOW externally";
    }
    if (s.up == 1 && s.down == 0)
    {
        return "floating / high-Z (weak pull only)";
    }
    return "inconsistent";
}

void logLine(const char *name, int pin)
{
    const LineState state = readLineState(pin);
    printf("GNSS pre-init line %-9s IO%-2d: pullup_read=%d pulldown_read=%d -> %s\n", name,
           pin, state.up, state.down, describeLine(state));
    fflush(stdout);
}

void sniffPps()
{
    gpio_reset_pin((gpio_num_t)kPpsPin);
    gpio_set_direction((gpio_num_t)kPpsPin, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)kPpsPin, GPIO_FLOATING);
    vTaskDelay(pdMS_TO_TICKS(10));

    int last = gpio_get_level((gpio_num_t)kPpsPin);
    const int initial = last;
    int transitions = 0;
    int high = 0;
    int samples = 0;
    const TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(1200))
    {
        const int level = gpio_get_level((gpio_num_t)kPpsPin);
        if (level != last)
        {
            ++transitions;
            last = level;
        }
        high += level;
        ++samples;
        esp_rom_delay_us(100);
    }
    printf("GNSS pre-init PPS IO%d: 1.2s sample initial=%d transitions=%d high=%d/%d\n",
           kPpsPin, initial, transitions, high, samples);
    fflush(stdout);
}

int hexNibble(char c)
{
    if (c >= '0' && c <= '9')
    {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F')
    {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f')
    {
        return c - 'a' + 10;
    }
    return -1;
}

bool hasGoodChecksum(const char *sentence)
{
    if (sentence == nullptr || sentence[0] != '$')
    {
        return false;
    }
    const char *star = strchr(sentence + 1, '*');
    if (star == nullptr || star[1] == '\0' || star[2] == '\0')
    {
        return false;
    }
    const int hi = hexNibble(star[1]);
    const int lo = hexNibble(star[2]);
    if (hi < 0 || lo < 0)
    {
        return false;
    }
    uint8_t checksum = 0;
    for (const char *p = sentence + 1; p < star; ++p)
    {
        checksum ^= static_cast<uint8_t>(*p);
    }
    return checksum == static_cast<uint8_t>((hi << 4) | lo);
}

void rememberType(CaptureStats &st, const char *type)
{
    for (int i = 0; i < st.type_count; ++i)
    {
        if (strcmp(st.types[i], type) == 0)
        {
            return;
        }
    }
    if (st.type_count < kTypeMax)
    {
        strncpy(st.types[st.type_count], type, 7);
        st.types[st.type_count][7] = '\0';
        ++st.type_count;
    }
}

void handleSentence(const char *raw, CaptureStats &st)
{
    char sentence[kSampleLen] = {};
    strncpy(sentence, raw, sizeof(sentence) - 1);

    if (sentence[0] != '$' || strlen(sentence) < 7)
    {
        ++st.checksum_bad;
        return;
    }

    const bool good = hasGoodChecksum(sentence);
    if (!good)
    {
        ++st.checksum_bad;
        return;
    }
    ++st.checksum_ok;

    char type[8] = {};
    memcpy(type, sentence + 1, 5);
    type[5] = '\0';
    rememberType(st, type);

    if (st.sample_count < static_cast<int>(kSampleMax))
    {
        strncpy(st.samples[st.sample_count], sentence, kSampleLen - 1);
        ++st.sample_count;
    }

    const char *formatter = type + 2;
    if (strcmp(formatter, "GGA") == 0)
    {
        char copy[kSampleLen] = {};
        strncpy(copy, sentence, sizeof(copy) - 1);
        char *fields[16] = {};
        int n = 0;
        fields[n++] = copy;
        for (char *p = copy; *p != '\0' && n < 16; ++p)
        {
            if (*p == ',')
            {
                *p = '\0';
                fields[n++] = p + 1;
            }
        }
        if (n > 7)
        {
            st.have_gga = true;
            st.gga_quality = atoi(fields[6]);
            st.gga_sats = atoi(fields[7]);
            strncpy(st.last_gga, sentence, kSampleLen - 1);
        }
    }
    else if (strcmp(formatter, "RMC") == 0)
    {
        char copy[kSampleLen] = {};
        strncpy(copy, sentence, sizeof(copy) - 1);
        char *fields[16] = {};
        int n = 0;
        fields[n++] = copy;
        for (char *p = copy; *p != '\0' && n < 16; ++p)
        {
            if (*p == ',')
            {
                *p = '\0';
                fields[n++] = p + 1;
            }
        }
        if (n > 2)
        {
            st.have_rmc = true;
            st.rmc_status = fields[2][0];
            strncpy(st.last_rmc, sentence, kSampleLen - 1);
        }
    }
    else if (strcmp(formatter, "GSV") == 0)
    {
        char copy[kSampleLen] = {};
        strncpy(copy, sentence, sizeof(copy) - 1);
        char *fields[24] = {};
        int n = 0;
        fields[n++] = copy;
        for (char *p = copy; *p != '\0' && n < 24; ++p)
        {
            if (*p == ',')
            {
                *p = '\0';
                fields[n++] = p + 1;
            }
        }
        if (n > 3)
        {
            const char talker[3] = {type[0], type[1], '\0'};
            const int total = atoi(fields[3]);
            bool updated = false;
            for (int i = 0; i < st.gsv_count; ++i)
            {
                if (strcmp(st.gsv_talker[i], talker) == 0)
                {
                    st.gsv_total[i] = total;
                    updated = true;
                    break;
                }
            }
            if (!updated && st.gsv_count < 8)
            {
                strncpy(st.gsv_talker[st.gsv_count], talker, 2);
                st.gsv_talker[st.gsv_count][2] = '\0';
                st.gsv_total[st.gsv_count] = total;
                ++st.gsv_count;
            }
        }
    }
    else if (strcmp(formatter, "TXT") == 0)
    {
        st.have_txt = true;
        strncpy(st.last_txt, sentence, kSampleLen - 1);
    }
}

void handleRawLine(const char *line, CaptureStats &st)
{
    ++st.lines;
    static char cleaned[kLineMax];
    size_t out = 0;
    for (const char *p = line; *p != '\0' && out + 1 < sizeof(cleaned); ++p)
    {
        const unsigned char c = static_cast<unsigned char>(*p);
        if (c == '\r' || c == '\n')
        {
            continue;
        }
        if (c >= 0x20 && c < 0x7F)
        {
            cleaned[out++] = static_cast<char>(c);
        }
    }
    cleaned[out] = '\0';

    const char *dollar = strchr(cleaned, '$');
    if (dollar == nullptr)
    {
        ++st.non_nmea;
        return;
    }
    ++st.nmea_lines;
    handleSentence(dollar, st);
}

void printStats(const char *label, const CaptureStats &st)
{
    printf("GNSS capture[%s]: bytes=%u lines=%u nmea_lines=%u checksum_ok=%u checksum_bad=%u "
           "non_nmea=%u overflows=%u pps_transitions=%u pps_high=%d/%d\n",
           label, (unsigned)st.bytes, (unsigned)st.lines, (unsigned)st.nmea_lines,
           (unsigned)st.checksum_ok, (unsigned)st.checksum_bad, (unsigned)st.non_nmea,
           (unsigned)st.overflows, (unsigned)st.pps_edges, st.pps_high, st.pps_samples);
    printf("GNSS types[%s]:", label);
    for (int i = 0; i < st.type_count; ++i)
    {
        printf(" %s", st.types[i]);
    }
    printf("\n");
    for (int i = 0; i < st.sample_count; ++i)
    {
        printf("GNSS nmea[%s][%d]: %s\n", label, i + 1, st.samples[i]);
    }
    if (st.have_gga)
    {
        printf("GNSS fix[%s]: GGA quality=%d sats_used=%d\n", label, st.gga_quality,
               st.gga_sats);
    }
    if (st.have_rmc)
    {
        printf("GNSS fix[%s]: RMC status=%c\n", label, st.rmc_status);
    }
    if (st.gsv_count > 0)
    {
        int sum = 0;
        printf("GNSS sats_in_view[%s]:", label);
        for (int i = 0; i < st.gsv_count; ++i)
        {
            printf(" %s=%d", st.gsv_talker[i], st.gsv_total[i]);
            sum += st.gsv_total[i];
        }
        printf(" total=%d\n", sum);
    }
    if (st.have_txt)
    {
        printf("GNSS module text[%s]: %s\n", label, st.last_txt);
    }
    printf("GNSS summary[%s]: %s\n", label,
           st.checksum_ok > 0 ? "VALID NMEA RECEIVED" : "no valid NMEA");
    fflush(stdout);
}

void captureFor(int duration_ms)
{
    CaptureStats &st = g_capture;
    memset(&st, 0, sizeof(st));
    st.gga_quality = -1;
    st.gga_sats = -1;
    st.rmc_status = '?';

    static char line[kLineMax];
    size_t line_len = 0;
    int last_pps = gpio_get_level((gpio_num_t)kPpsPin);

    const TickType_t start = xTaskGetTickCount();
    const TickType_t duration = pdMS_TO_TICKS(duration_ms);
    while ((xTaskGetTickCount() - start) < duration)
    {
        char chunk[128] = {};
        const int got = gnss_dev_read_noblock(GNSS_DEV_0, chunk, sizeof(chunk));
        if (got > 0)
        {
            st.bytes += static_cast<uint32_t>(got);
            for (int i = 0; i < got; ++i)
            {
                const char c = chunk[i];
                if (c == '\r')
                {
                    continue;
                }
                if (c == '\n')
                {
                    if (line_len > 0)
                    {
                        line[line_len] = '\0';
                        handleRawLine(line, st);
                    }
                    line_len = 0;
                    continue;
                }
                if (line_len + 1 < sizeof(line))
                {
                    line[line_len++] = c;
                }
                else
                {
                    ++st.overflows;
                    line_len = 0;
                }
            }
        }

        const int pps = gpio_get_level((gpio_num_t)kPpsPin);
        if (pps != last_pps)
        {
            ++st.pps_edges;
            last_pps = pps;
        }
        st.pps_high += pps;
        ++st.pps_samples;
    }

    if (line_len > 0)
    {
        line[line_len] = '\0';
        handleRawLine(line, st);
    }
}

}  // namespace

extern "C" void gnssBringupTestRun(void)
{
    printf("\n\n##### GNSS BRING-UP TEST (real BSP UART1 path) #####\n");
    fflush(stdout);

    logLine("moduleTX", kUartRxPin);
    logLine("moduleRX", kUartTxPin);
    logLine("PPS", kPpsPin);
    sniffPps();

    int cfg_tx = -1;
    int cfg_rx = -1;
    gnss_dev_get_uart_pins(&cfg_tx, &cfg_rx);
    const int init_ret = gnss_dev_init(GNSS_DEV_0);
    printf("GNSS gnss_dev_init ret=%d (0=ok) configured tx=IO%d rx=IO%d baud=115200 8N1\n",
           init_ret, cfg_tx, cfg_rx);
    fflush(stdout);
    if (init_ret != 0)
    {
        printf("GNSS TEST ABORTED: UART init failed\n");
        fflush(stdout);
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    captureFor(30000);
    printStats("115200", g_capture);
    bool found = g_capture.checksum_ok > 0;

    if (!found)
    {
        printf("GNSS 115200 produced no valid NMEA; retrying other common GNSS baud rates\n");
        fflush(stdout);
        const struct
        {
            int baud;
            const char *label;
        } rates[] = {
            {9600, "9600"},       {38400, "38400"},   {57600, "57600"},
            {230400, "230400"},   {4800, "4800"},     {19200, "19200"},
            {921600, "921600"},
        };
        for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i)
        {
            const esp_err_t baud_err = uart_set_baudrate(UART_NUM_1, rates[i].baud);
            printf("GNSS retry: uart_set_baudrate(%d)=%s(%d)\n", rates[i].baud,
                   esp_err_to_name(baud_err), (int)baud_err);
            fflush(stdout);
            if (baud_err != ESP_OK)
            {
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            captureFor(2500);
            printStats(rates[i].label, g_capture);
            if (g_capture.checksum_ok > 0)
            {
                found = true;
                break;
            }
        }
        uart_set_baudrate(UART_NUM_1, 115200);
    }

    if (found)
    {
        printf("GNSS TEST DONE: module is talking, valid NMEA checksum sentences=%u\n",
               (unsigned)g_capture.checksum_ok);
        if (g_capture.have_gga)
        {
            printf("GNSS TEST DONE: fix snapshot GGA quality=%d sats_used=%d RMC status=%c "
                   "(quality=0/status=V simply means no satellite fix yet)\n",
                   g_capture.gga_quality, g_capture.gga_sats,
                   g_capture.have_rmc ? g_capture.rmc_status : '?');
        }
    }
    else
    {
        printf("GNSS TEST DONE: NO valid NMEA at any tried baud rate; module not talking on "
               "IO15/IO16 at 115200\n");
    }
    fflush(stdout);
}
