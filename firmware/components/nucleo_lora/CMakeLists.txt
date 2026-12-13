idf_component_register(
    SRCS "nucleo_lora.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_spi esp_http_server esp_timer nucleo_board nucleo_storage cjson
)
