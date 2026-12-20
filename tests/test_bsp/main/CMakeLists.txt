idf_component_register(SRCS "test_bsp_main.cpp" "xl9555_cold_probe.cpp" "xl9555_functional_test.cpp" "gnss_bringup_test.cpp" "power_adc_bringup_test.cpp" "sdcard_spi_bringup_test.cpp" "imu_i2c_bringup_test.cpp"
                        PRIV_INCLUDE_DIRS "../../../components/bsp/devices/include"
                        "../../../components/bsp/drivers/include"
                        PRIV_REQUIRES bsp platform_abstraction driver esp_driver_gpio esp_driver_uart esp_adc)
