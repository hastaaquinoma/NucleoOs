idf_component_register(
    SRCS "nucleo_gps.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_http_server esp_timer nucleo_ui nucleo_board nucleo_storage
)
