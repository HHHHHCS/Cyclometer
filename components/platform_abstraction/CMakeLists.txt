set(src_dirs
        log
        time
        sync)

idf_component_register(SRC_DIRS ${src_dirs}
                        INCLUDE_DIRS include
                        REQUIRES log freertos esp_timer)
