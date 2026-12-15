cmake_minimum_required(VERSION 3.13)

add_library(bt_kmn STATIC
    src/command_dispatcher.c
    src/command_reader.c
    src/logger.c
    src/bluetooth.c
)

target_include_directories(bt_kmn PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(bt_kmn PUBLIC
    pico_stdlib
    hardware_uart
)
