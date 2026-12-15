cmake_minimum_required(VERSION 3.13)

add_library(bt_kmn STATIC
    src/command_dispatcher.c
    src/command_reader.c
    src/logger.c
    src/transports/uart.c
)

target_include_directories(bt_kmn PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(bt_kmn PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(bt_kmn PUBLIC
    pico_stdlib
    hardware_uart
)

if(PICO_BOARD STREQUAL "pico_w")
    target_sources(bt_kmn PRIVATE
        src/transports/picow_classic.c
        src/transports/tx_buffer.c
    )

    set(BT_KMN_BTSTACK_CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/include/bt_kmn"
        CACHE PATH "Directory containing btstack_config.h")
    if(NOT EXISTS "${BT_KMN_BTSTACK_CONFIG_DIR}/btstack_config.h")
        message(FATAL_ERROR "BT_KMN_BTSTACK_CONFIG_DIR must contain btstack_config.h")
    endif()

    target_include_directories(bt_kmn PUBLIC
        "${BT_KMN_BTSTACK_CONFIG_DIR}"
    )

    target_link_libraries(bt_kmn PUBLIC
        pico_cyw43_arch_none
        pico_btstack_classic
        pico_btstack_cyw43
    )
endif()
