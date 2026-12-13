idf_component_register(
    SRCS "nucleo_cap.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c nucleo_gps nucleo_lora nucleo_cc1101 nucleo_nfc
)
