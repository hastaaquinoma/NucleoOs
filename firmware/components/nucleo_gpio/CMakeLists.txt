idf_component_register(
    SRCS "nucleo_gpio.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_i2c esp_http_server cjson nucleo_auth
)
