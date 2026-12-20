# Recursively glob all source directories so leaf dirs need not be listed
# explicitly as device sources are consolidated under devices/<unit>/<dev>/.
# The explicit drivers/devices roots keep each top-level dir's own *.c files.
file(GLOB_RECURSE src_entries
        LIST_DIRECTORIES true
        drivers/*
        devices/*)
set(src_dirs
        drivers
        devices)
foreach(entry ${src_entries})
    if(IS_DIRECTORY ${entry})
        file(GLOB entry_sources ${entry}/*.c)
        if(entry_sources)
            list(APPEND src_dirs ${entry})
        endif()
    endif()
endforeach()

set(priv_include_dirs
        drivers/include
        devices/include)

set(priv_requires
        driver
        platform_abstraction
        esp_lcd
        esp_adc
        esp_driver_uart
        esp_driver_ledc
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_spi
        esp_driver_sdspi
        sdmmc
        fatfs
        nvs_flash
        wear_levelling)

idf_component_register(SRC_DIRS ${src_dirs}
                        INCLUDE_DIRS include
                        PRIV_INCLUDE_DIRS ${priv_include_dirs}
                        PRIV_REQUIRES ${priv_requires})

component_compile_options(-ffast-math
                                 -O3
                                 -Wno-error=format=-Wno-format)
