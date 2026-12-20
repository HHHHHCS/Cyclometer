cmake_minimum_required(VERSION 3.16)
project(hmi_ui_preview LANGUAGES C CXX)

# Stand-alone host preview: this directory never enters the ESP-IDF build.
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# LVGL heap size (KiB) for the host preview.  Consumed by lv_conf.h through a
# compile definition on both the C library and the C++ executable targets.
set(HMI_PREVIEW_LV_MEM_KB 128 CACHE STRING "LVGL heap size in KiB for the host preview")
if(NOT HMI_PREVIEW_LV_MEM_KB MATCHES "^[0-9]+$")
    message(FATAL_ERROR "HMI_PREVIEW_LV_MEM_KB must be a positive integer (KiB), got '${HMI_PREVIEW_LV_MEM_KB}'")
endif()
if(HMI_PREVIEW_LV_MEM_KB LESS 32)
    message(FATAL_ERROR "HMI_PREVIEW_LV_MEM_KB must be at least 32 KiB, got ${HMI_PREVIEW_LV_MEM_KB}")
endif()
message(STATUS "HMI preview LVGL heap: ${HMI_PREVIEW_LV_MEM_KB} KiB")

set(LVGL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../managed_components/lvgl__lvgl")
set(UI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../components/apps/hmi/ui")

if(NOT EXISTS "${LVGL_DIR}/lvgl.h")
    message(FATAL_ERROR "LVGL checkout not found at ${LVGL_DIR}")
endif()
if(NOT EXISTS "${UI_DIR}/lvgl/lvgl_ui.cpp")
    message(FATAL_ERROR "UI sources not found at ${UI_DIR}")
endif()

# Compile LVGL 8.4 directly from the repository-managed component.  Disabled
# modules are compiled out by lv_conf.h; no prebuilt library is used.
file(GLOB_RECURSE LVGL_SOURCES CONFIGURE_DEPENDS "${LVGL_DIR}/src/*.c")

add_library(lvgl_host STATIC ${LVGL_SOURCES})
target_include_directories(lvgl_host PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${LVGL_DIR}"
    "${LVGL_DIR}/src")
target_compile_definitions(lvgl_host PUBLIC
    LV_CONF_INCLUDE_SIMPLE
    HMI_PREVIEW_LV_MEM_KB=${HMI_PREVIEW_LV_MEM_KB})
target_compile_options(lvgl_host PRIVATE -O2 -w)

add_executable(hmi_ui_preview
    main.cpp
    preview_platform.cpp
    "${UI_DIR}/lvgl/lvgl_ui.cpp")
target_include_directories(hmi_ui_preview PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${UI_DIR}"
    "${UI_DIR}/lvgl")
target_compile_definitions(hmi_ui_preview PRIVATE
    LV_CONF_INCLUDE_SIMPLE
    HMI_PREVIEW_LV_MEM_KB=${HMI_PREVIEW_LV_MEM_KB})
target_compile_options(hmi_ui_preview PRIVATE -O2 -Wall -Wextra -Wpedantic)
target_link_libraries(hmi_ui_preview PRIVATE lvgl_host)
