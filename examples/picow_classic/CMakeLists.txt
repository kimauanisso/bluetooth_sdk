cmake_minimum_required(VERSION 3.13)

if(NOT PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()

if(NOT PICO_SDK_PATH)
    message(FATAL_ERROR "Set PICO_SDK_PATH to the Raspberry Pi Pico SDK directory")
endif()

if(NOT PICO_BOARD)
    set(PICO_BOARD pico_w)
endif()

if(NOT PICO_BOARD STREQUAL "pico_w")
    message(FATAL_ERROR "This example requires PICO_BOARD=pico_w")
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(bt_kmn_picow_classic_example C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_subdirectory(../.. bt_kmn)

add_executable(bt_kmn_picow_classic_example
    main.c
    led_commands.c
)

target_link_libraries(bt_kmn_picow_classic_example PRIVATE bt_kmn)

pico_enable_stdio_uart(bt_kmn_picow_classic_example 1)
pico_enable_stdio_usb(bt_kmn_picow_classic_example 1)
pico_add_extra_outputs(bt_kmn_picow_classic_example)
