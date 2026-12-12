idf_component_register(
    SRCS "store_engine.c" "store_verify.c" "store_keys.c" "nucleo_store.c"
    INCLUDE_DIRS "include"
    # nucleo_sdcontent: the HTTPS transport, SHA-256 and registry merge/drop (host-tested together:
    # npm run store:test). nucleo_i18n_lang resolves at final link, like nucleo_sdcontent's.
    REQUIRES nucleo_sdcontent nucleo_storage nucleo_board mbedtls esp_app_format freertos
)

# IDF 6.x: legacy mbedTLS crypto headers live in TF-PSA-Crypto's private include dir
# (mbedtls/private/*.h); implementations are still built. No-op on IDF <=5.x layouts
# where the dir does not exist (the plain <mbedtls/...> includes resolve there).
if(DEFINED ENV{IDF_PATH} AND EXISTS "$ENV{IDF_PATH}/components/mbedtls/mbedtls/tf-psa-crypto/drivers/builtin/include")
    target_include_directories(${COMPONENT_LIB} PRIVATE "$ENV{IDF_PATH}/components/mbedtls/mbedtls/tf-psa-crypto/drivers/builtin/include")
endif()
