idf_component_register(
    SRCS "app_main.c"
         "../../src/noclock_twoway.c"
         "../../src/softsim_gate.c"
         "../../src/novsa_dsp.c"
         "../../src/novsa_sync.c"
         "../../src/nodss_nr_vsa.c"
         "../../src/noclock_lte.c"
         "../../src/noclock_metro.c"
    INCLUDE_DIRS "." "../../include"
    REQUIRES esp_sdr nvs_flash
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
