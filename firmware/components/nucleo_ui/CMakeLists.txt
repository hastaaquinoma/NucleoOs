idf_component_register(
    SRCS "nucleo_ui.cpp" "nucleo_ui_modal.cpp" "nucleo_theme.cpp"
         "nucleo_extdisp.cpp" "extdisp_mirror.cpp" "extdisp_probe.c"
         "extdisp_touch.c" "extdisp_chrome.cpp"
    INCLUDE_DIRS "include"
    REQUIRES m5stack__m5gfx nucleo_kbd nucleo_board nucleo_power esp_timer cjson
             nucleo_storage esp_driver_spi esp_driver_gpio esp_app_format
)

# IDF 6.x migration: M5GFX (<=0.2.x) includes <driver/ledc.h> expecting the old umbrella
# `driver` component to re-export it; in 6.x that header lives in esp_driver_ledc and
# M5GFX's own REQUIRES no longer pulls it in. Add the include dir to the M5GFX target.
if(EXISTS "$ENV{IDF_PATH}/components/esp_driver_ledc/include")
    idf_component_get_property(_m5gfx_lib m5stack__m5gfx COMPONENT_LIB)
    if(_m5gfx_lib)
        target_include_directories(${_m5gfx_lib} PRIVATE "$ENV{IDF_PATH}/components/esp_driver_ledc/include")
    endif()
endif()
