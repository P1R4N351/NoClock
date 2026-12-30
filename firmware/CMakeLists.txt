cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/components")
option(SDR_ENABLE_TX "Enable opt-in SoftSIM-gated RX/TX variant" OFF)
if(SDR_ENABLE_TX)
    if(DEFINED SDKCONFIG_DEFAULTS)
        list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.tx")
    else()
        set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults" "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.tx")
    endif()
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
if(SDR_ENABLE_TX)
    idf_build_set_property(COMPILE_DEFINITIONS "SDR_ENABLE_TX=1" APPEND)
endif()

set(PROJECT_VER "1.1.0")
project(noclock_fw)

if(NOT SDR_ENABLE_TX)
add_custom_command(
    TARGET ${project_elf} POST_BUILD
    COMMAND ${CMAKE_COMMAND}
        -DNM=${CMAKE_NM}
        -DELF=$<TARGET_FILE:${project_elf}>
        -P ${CMAKE_CURRENT_LIST_DIR}/no_tx.cmake
    COMMENT "Verifying receive-only ELF (no_tx.cmake)"
)
endif()
