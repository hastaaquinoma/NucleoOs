idf_component_register(
    SRCS "nucleo_cc1101.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_spi esp_timer nucleo_board
)
