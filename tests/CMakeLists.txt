cmake_minimum_required(VERSION 3.13)
project(bt_kmn_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

add_executable(test_command_reader
    test_command_reader.c
    ../src/command_reader.c
)
foreach(case valid empty overflow reset)
    add_test(NAME command_reader_${case} COMMAND test_command_reader ${case})
endforeach()
