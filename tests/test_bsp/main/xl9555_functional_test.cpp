/* XL9555 functional test through the REAL BSP driver (xl9555.c + drv_i2c.c),
 * followed by the real display bring-up path.
 *
 * The cold probe only proves the expander answers its address. This file
 * exercises what the product firmware actually does: open the expander, read
 * the input port, turn P06 into an output, drive the panel reset pulse, then
 * poll the key inputs so a key press shows up as a bit change.
 *
 * Afterwards display_dev_init() runs the production ST7789 bring-up (which
 * itself opens the expander and runs the power/reset sequence) and the panel
 * is cycled through solid colours.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"

extern "C" {
#include "drv_i2c.h"
}

#include "input/xl9555.h"

#include "display.h"

namespace
{

constexpr uint16_t kLcdResetMask = (uint16_t)(1u << 6);  /* P06 -> LCD_RST */
constexpr uint16_t kSlcdPwrMask = (uint16_t)(1u << 11);  /* P13, NC on this board */
constexpr uint16_t kKeyMask = (uint16_t)0x002F;          /* P00..P03, P05; P04 is grounded common */

} // namespace

extern "C" void xl9555FunctionalTestRun(void)
{
    printf("\n\n##### XL9555 FUNCTIONAL TEST (real BSP driver) #####\n");
    fflush(stdout);

    const struct I2CAttribute *attr = xl9555_input_get_default_i2c_attr();
    const uint8_t addr = xl9555_input_get_default_dev_addr();
    printf("bus: port=%d sda=%d scl=%d hz=%u addr=0x%02x\n", (int)attr->port_id,
           attr->port_cfg.sda_pin, attr->port_cfg.scl_pin,
           (unsigned)attr->port_cfg.clk_speed_hz, (unsigned)addr);
    fflush(stdout);

    Xl9555Handle_t *h = nullptr;
    const int open_ret = xl9555_open(attr, addr, &h);
    printf("open ret=%d (0=ok)\n", open_ret);
    fflush(stdout);
    if (open_ret != 0 || h == nullptr)
    {
        printf("FUNCTIONAL TEST ABORTED: expander did not open\n");
        fflush(stdout);
        return;
    }

    uint16_t input = 0;
    int ret = xl9555_read(h, &input);
    printf("read input port: ret=%d value=0x%04x (expect 0xFFFF with keys released)\n", ret,
           (unsigned)input);
    fflush(stdout);

    ret = xl9555_configure_output(h, kLcdResetMask);
    printf("configure P06 as output: ret=%d\n", ret);
    fflush(stdout);

    ret = xl9555_write(h, kSlcdPwrMask, 0);
    printf("set P13 (SLCD_PWR, NC on this board): ret=%d\n", ret);
    fflush(stdout);

    ret = xl9555_write(h, 0, kLcdResetMask);
    printf("drive P06 (LCD_RST) low: ret=%d\n", ret);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(20));

    ret = xl9555_write(h, kLcdResetMask, 0);
    printf("release P06 (LCD_RST) high: ret=%d\n", ret);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(20));

    ret = xl9555_read(h, &input);
    printf("read input port again: ret=%d value=0x%04x\n", ret, (unsigned)input);
    fflush(stdout);

    printf("\n===== KEY POLLING (40 s) -- press KEY0..KEY5 =====\n");
    printf("P00=KEY3 P01=KEY4 P02=KEY5 P03=KEY2 P05=KEY0; P04=GND common (active low)\n");
    fflush(stdout);

    uint16_t last = input;
    for (int i = 0; i < 400; ++i)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
        uint16_t now = 0;
        const int r = xl9555_read(h, &now);
        if (r != 0)
        {
            printf("read failed ret=%d\n", r);
            fflush(stdout);
            continue;
        }
        const uint16_t changed = (uint16_t)(now ^ last);
        if (changed != 0)
        {
            const uint16_t pressed = (uint16_t)(~now & kKeyMask);
            printf("KEY change: input=0x%04x changed=0x%04x pressed_mask=0x%02x\n",
                   (unsigned)now, (unsigned)changed, (unsigned)pressed);
            fflush(stdout);
            last = now;
        }
        if (i % 50 == 49)
        {
            printf("key poll heartbeat: input=0x%04x\n", (unsigned)now);
            fflush(stdout);
        }
    }

    xl9555_close(h);
    printf("FUNCTIONAL TEST DONE\n");
    fflush(stdout);
}

extern "C" void xl9555DisplayTestRun(void)
{
    printf("\n\n##### DISPLAY BRING-UP (real BSP path) #####\n");
    fflush(stdout);

    const int init_ret = display_dev_init(DISPLAY_DEV_0);
    printf("display_dev_init ret=%d\n", init_ret);
    fflush(stdout);

    uint16_t w = 0;
    uint16_t h = 0;
    display_dev_get_resolution(DISPLAY_DEV_0, &w, &h);
    printf("resolution %ux%u\n", (unsigned)w, (unsigned)h);
    fflush(stdout);
    if (w == 0 || h == 0)
    {
        printf("no resolution, aborting panel cycle\n");
        fflush(stdout);
        return;
    }

    const size_t px = (size_t)w * (size_t)h;
    uint16_t *buf = (uint16_t *)heap_caps_malloc(px * sizeof(uint16_t), MALLOC_CAP_DMA);
    const bool used_dma = (buf != nullptr);
    if (buf == nullptr)
    {
        buf = (uint16_t *)malloc(px * sizeof(uint16_t));
    }
    if (buf == nullptr)
    {
        printf("buffer alloc failed (%u bytes)\n", (unsigned)(px * sizeof(uint16_t)));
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
        {"black", 0x0000},
    };
    const size_t color_count = sizeof(colors) / sizeof(colors[0]);

    for (int cycle = 0; cycle < 2; ++cycle)
    {
        for (size_t c = 0; c < color_count; ++c)
        {
            for (size_t i = 0; i < px; ++i)
            {
                buf[i] = colors[c].color;
            }
            const int draw_ret = display_dev_draw_bitmap(DISPLAY_DEV_0, 0, 0, w, h, buf);
            const int commit_ret =
                display_dev_commit(DISPLAY_DEV_0, DISPLAY_REFRESH_MODE_FULL);
            printf("PANEL cycle=%d %s draw=%d commit=%d\n", cycle, colors[c].name, draw_ret,
                   commit_ret);
            fflush(stdout);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    if (used_dma)
    {
        heap_caps_free(buf);
    }
    else
    {
        free(buf);
    }
    printf("DISPLAY TEST DONE\n");
    fflush(stdout);
}
