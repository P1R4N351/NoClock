set(_SRCS "app_main.c"
          "watcher_trial.c"
          "../../src/novsa_dsp.c"
          "../../src/novsa_sync.c"
          "../../src/nodss_nr_vsa.c"
          "../../src/noclock_lte.c"
          "../../src/noclock_metro.c")
if(SDR_ENABLE_TX)
    list(APPEND _SRCS "../../src/noclock_twoway.c" "../../src/softsim_gate.c")
endif()
set(_REQ esp_sdr nvs_flash app_update esp_partition esp_timer
         esp_driver_gpio esp_driver_spi esp_driver_i2c
         esp_driver_sdspi sdmmc fatfs esp_app_format)
idf_component_register(
    SRCS ${_SRCS}
    INCLUDE_DIRS "." "../../include"
    REQUIRES ${_REQ}
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
