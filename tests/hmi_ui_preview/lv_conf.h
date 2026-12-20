#ifndef LV_CONF_H
#define LV_CONF_H

/* Host-only LVGL 8.4 configuration for the real HMI UI preview.
 * Colour, fonts, canvas and theme settings mirror what the firmware uses. */

#include <stdint.h>

#define LV_COLOR_DEPTH 16
#define LV_COLOR_16_SWAP 0
#define LV_COLOR_SCREEN_TRANSP 0

#define LV_MEM_CUSTOM 0
#ifndef HMI_PREVIEW_LV_MEM_KB
#define HMI_PREVIEW_LV_MEM_KB 128
#endif
#define LV_MEM_SIZE (HMI_PREVIEW_LV_MEM_KB * 1024U)
#define LV_MEM_ADR 0
#define LV_MEM_BUF_MAX_NUM 16

#define LV_DISP_DEF_REFR_PERIOD 16
#define LV_INDEV_DEF_READ_PERIOD 30
#define LV_DPI_DEF 130

#define LV_DRAW_COMPLEX 1
#define LV_SHADOW_CACHE_SIZE 0
#define LV_IMG_CACHE_DEF_SIZE 0
#define LV_LAYER_SIMPLE_BUF_SIZE (24U * 1024U)

#define LV_USE_PERF_MONITOR 0
/* Must stay 0: LVGL 8.4 caches the on-screen monitor label statically, which
 * would dangle after a display is removed and re-created in the preview. */
#define LV_USE_MEM_MONITOR 0
#define LV_USE_LOG 0
#define LV_USE_ASSERT_NULL 1
#define LV_USE_ASSERT_MALLOC 1
#define LV_USE_ASSERT_STYLE 0
#define LV_USE_ASSERT_MEM_INTEGRITY 0
#define LV_USE_ASSERT_OBJ 0
#define LV_ASSERT_HANDLER_INCLUDE <stdlib.h>
#define LV_ASSERT_HANDLER { abort(); }
#define LV_SPRINTF_CUSTOM 0

#define LV_FONT_MONTSERRAT_12 1
#define LV_FONT_MONTSERRAT_14 1
#define LV_FONT_MONTSERRAT_16 1
#define LV_FONT_MONTSERRAT_18 1
#define LV_FONT_MONTSERRAT_20 1
#define LV_FONT_MONTSERRAT_24 1
#define LV_FONT_MONTSERRAT_40 1
#define LV_FONT_DEFAULT &lv_font_montserrat_14
#define LV_FONT_FMT_TXT_LARGE 0
#define LV_USE_FONT_COMPRESSED 0

#define LV_USE_CANVAS 1
#define LV_USE_ARC 1
#define LV_USE_BAR 1
#define LV_USE_LABEL 1
#define LV_USE_LINE 1
#define LV_USE_SNAPSHOT 0
#define LV_USE_SDL 0
#define LV_USE_GPU_SDL 0
#define LV_USE_PNG 0
#define LV_USE_BMP 0
#define LV_USE_GIF 0
#define LV_USE_QRCODE 0
#define LV_USE_FREETYPE 0
#define LV_USE_TINY_TTF 0
#define LV_USE_RLOTTIE 0
#define LV_USE_FFMPEG 0

/* No OS, FS, logging, GPU or snapshot support is needed on the host. */
#define LV_USE_OS LV_OS_NONE
#define LV_USE_FS_STDIO 0
#define LV_USE_FS_POSIX 0
#define LV_USE_FS_WIN32 0
#define LV_USE_FS_FATFS 0
#define LV_USE_FS_LITTLEFS 0

#define LV_THEME_DEFAULT_DARK 1
#define LV_USE_THEME_DEFAULT 1

#endif /* LV_CONF_H */
