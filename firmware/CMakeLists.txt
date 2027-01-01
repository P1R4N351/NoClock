cmake_minimum_required(VERSION 3.16)
set(SDR_BOARD "m5sticks3" CACHE STRING "Board: m5sticks3 or sensecap-watcher")
set_property(CACHE SDR_BOARD PROPERTY STRINGS m5sticks3 sensecap-watcher)
if(NOT SDR_BOARD STREQUAL "m5sticks3" AND NOT SDR_BOARD STREQUAL "sensecap-watcher")
    message(FATAL_ERROR "SDR_BOARD must be m5sticks3 or sensecap-watcher (got '${SDR_BOARD}')")
endif()
option(SDR_ENABLE_TX "Enable opt-in SoftSIM-gated RX/TX variant" OFF)

set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(SDR_BOARD STREQUAL "sensecap-watcher")
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.sensecap-watcher")
endif()
if(SDR_ENABLE_TX)
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.tx")
endif()
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/components")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
if(SDR_BOARD STREQUAL "sensecap-watcher")
    idf_build_set_property(COMPILE_DEFINITIONS "SDR_BOARD_WATCHER=1" APPEND)
endif()
if(SDR_ENABLE_TX)
    idf_build_set_property(COMPILE_DEFINITIONS "SDR_ENABLE_TX=1" APPEND)
endif()

set(PROJECT_VER "1.2.0")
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
