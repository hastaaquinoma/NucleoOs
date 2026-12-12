idf_component_register(
    SRCS "fwsig.c" "fwsig_keys.c"
    INCLUDE_DIRS "include"
    REQUIRES mbedtls
)

# IDF 6.x: legacy mbedTLS crypto headers live in TF-PSA-Crypto's private include dir
# (mbedtls/private/*.h); implementations are still built. No-op on IDF <=5.x layouts
# where the dir does not exist (the plain <mbedtls/...> includes resolve there).
if(DEFINED ENV{IDF_PATH} AND EXISTS "$ENV{IDF_PATH}/components/mbedtls/mbedtls/tf-psa-crypto/drivers/builtin/include")
    target_include_directories(${COMPONENT_LIB} PRIVATE "$ENV{IDF_PATH}/components/mbedtls/mbedtls/tf-psa-crypto/drivers/builtin/include")
endif()
