idf_component_register(SRCS "mode_autonomous.c" "hbridge_driver.c" "main.c" "mode_manager.c"
                       PRIV_REQUIRES spi_flash
                       INCLUDE_DIRS ""
                       REQUIRES esp_driver_gpio esp_timer esp_driver_ledc
)
