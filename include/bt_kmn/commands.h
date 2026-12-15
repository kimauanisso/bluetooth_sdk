#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*bt_command_handler_t)(const char *params);

typedef struct bt_command {
  char *command;
  bt_command_handler_t method;
} bt_command_t;

#define CONCAT(a, b) a##b

// clang-format off
#define BT_COMMAND(command_name, command_method)                  \
  __attribute__((used))                                           \
  __attribute__((section("BT_COMMANDS")))                         \
  static const bt_command_t CONCAT(__bt_command_, command_name) = { \
      .command = #command_name,                                   \
      .method = command_method                                    \
  };

#define BT_COMMAND_DEFINE(command_name)                           \
  static void command_name(const char *params);                   \
  BT_COMMAND(command_name, command_name);                         \
  void command_name(const char *params)
// clang-format on

void bt_run_command(char bt_input[]);

#ifdef __cplusplus
}
#endif
