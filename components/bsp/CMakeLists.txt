set(src_dirs
        drivers
        devices
        devices/display
        devices/gnss
        devices/input
        devices/storage
        devices/imu
        devices/imu/gy91)

set(priv_include_dirs
        drivers/include
        devices/include)

set(priv_requires
        driver
        platform_abstraction
        esp_lcd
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
