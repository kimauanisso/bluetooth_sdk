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

add_executable(test_tx_buffer
    test_tx_buffer.c
    ../src/transports/tx_buffer.c
)
add_test(NAME tx_buffer COMMAND test_tx_buffer)

add_executable(test_command_dispatcher
    dispatcher/dispatcher_test.c
    dispatcher/test_void_dispatcher.c
    dispatcher/test_int_dispatcher.c
    dispatcher/test_float_dispatcher.c
    dispatcher/test_bool_dispatcher.c
    dispatcher/test_string_dispatcher.c
    dispatcher/test_invalid_dispatcher.c
    ../src/command_dispatcher.c
)
target_include_directories(test_command_dispatcher PRIVATE ../include)
foreach(case
    void_no_parameter void_with_parameter void_empty_parameter
    int_negative int_zero int_missing int_empty int_nonnumeric int_partial
    float_positive float_negative float_missing float_empty float_nonnumeric float_partial
    bool_true bool_false bool_missing bool_empty bool_uppercase bool_numeric
    string_value string_separator string_empty string_missing
    invalid_empty invalid_missing_name invalid_only_separator invalid_unknown invalid_case
    invalid_then_valid
)
    add_test(NAME command_dispatcher_${case} COMMAND test_command_dispatcher ${case})
endforeach()
