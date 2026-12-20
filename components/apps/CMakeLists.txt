set(src_dirs
        location
        attitude
        attitude/ekf
        navigation
        ride
        power_monitor
        hmi
        hmi/screen
        hmi/input
        hmi/backlight
        hmi/ui_proxy
        hmi/ui/lvgl)

set(priv_include_dirs
        location/include
        utilities/include
        power_monitor
        hmi)

set(priv_requires
        platform_abstraction
        bsp
        lvgl
        pthread)

idf_component_register(SRC_DIRS ${src_dirs}
                        INCLUDE_DIRS include
                        PRIV_INCLUDE_DIRS ${priv_include_dirs}
                        PRIV_REQUIRES ${priv_requires})

component_compile_options(-ffast-math
                            -std=gnu++17
                            -O3
                            -Wno-error=format=-Wno-format)

# The EKF validates sensor samples with std::isfinite and relies on IEEE NaN
# propagation for the innovation gates. Do not compile it under -ffast-math.
set_source_files_properties(attitude/ekf/attitude_ekf.cpp
                            PROPERTIES COMPILE_OPTIONS "-fno-fast-math")
