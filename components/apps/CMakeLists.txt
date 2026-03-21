set(src_dirs
        location
        attitude
        navigation
        ride
        hmi)

set(priv_include_dirs
        location/include
        utilities/include)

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
