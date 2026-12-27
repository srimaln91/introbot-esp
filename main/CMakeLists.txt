idf_component_register(SRCS "main.c"
                            "hbridge_driver.c"
                            "obstacle_sensor.c"
                            "mode_manager.c"
                            "mode_autonomous.c"
                            "mode_manual.c"
                            "wifi_prov.c"
                            "web_server.c"
                            "telemetry.c"
                       INCLUDE_DIRS ""
                       EMBED_TXTFILES "web/index.html"
                       PRIV_REQUIRES spi_flash
                       REQUIRES esp_driver_gpio esp_timer esp_driver_ledc
                                nvs_flash esp_netif esp_event esp_wifi esp_http_server protocomm
)
