#include "command_dispatcher.h"
#include "bt_kmn/commands.h"
#include <stdio.h>
#include <string.h>

extern const bt_command_t __start_BT_COMMANDS[];
extern const bt_command_t __stop_BT_COMMANDS[];

#define COMMAND_DELIMITER "="

static void parse_command(char *bt_input, char **bt_command, char **bt_params) {
  *bt_command = strtok(bt_input, COMMAND_DELIMITER);
  *bt_params = strtok(NULL, COMMAND_DELIMITER);
}

static bt_command_handler_t get_command(const char *command) {
  const bt_command_t *cmd = __start_BT_COMMANDS;
  while (cmd < __stop_BT_COMMANDS) {
    if (strcmp(cmd->command, command) == 0) {
      return cmd->method;
    }
    cmd++;
  }
  return NULL;
}

void bt_run_command(char bt_input[]) {
  char *command, *params;
  parse_command(bt_input, &command, &params);

  bt_command_handler_t method = get_command(command);
  if (method == NULL) {
    printf("Command not found\n");
    return;
  }

  method(params);
}
