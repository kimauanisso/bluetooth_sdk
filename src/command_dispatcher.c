#include "command_dispatcher.h"
#include "bt_kmn/commands.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern const bt_command_t __start_BT_COMMANDS[];
extern const bt_command_t __stop_BT_COMMANDS[];

#define COMMAND_SEPARATOR '='

typedef struct {
  const char *command;
  const char *param;
} command_ctx_t;

static command_ctx_t parse_command(char *bt_input) {
  // Validate empty input
  if (bt_input[0] == '\0') {
    return (command_ctx_t){NULL, NULL};
  }

  char *separator = strchr(bt_input, COMMAND_SEPARATOR);

  // Validate empty id
  if (bt_input == separator) {
    return (command_ctx_t){NULL, NULL};
  }

  char *command = bt_input;

  if (separator == NULL) {
    return (command_ctx_t){command, NULL};
  }

  *separator = '\0';
  char *param = separator + 1;
  return (command_ctx_t){command, param};
}

static const bt_command_t *get_command(const char *id) {
  const bt_command_t *cmd = __start_BT_COMMANDS;
  while (cmd < __stop_BT_COMMANDS) {
    if (strcmp(cmd->id, id) == 0) {
      return cmd;
    }
    cmd++;
  }
  return NULL;
}

static void dispatch_none_cmd(bt_command_t command, const char *param) {
  // void commands should not have params
  if (param != NULL) {
    // TODO: Error message
    return;
  }
  command.handler.none();
}

static void dispatch_int_cmd(bt_command_t command, const char *param) {
  if (param == NULL) {
    // TODO: Error message
    return;
  }

  char *endPtr;
  int val = strtol(param, &endPtr, 10);
  if (endPtr == param || *endPtr != '\0') {
    // TODO: Parsing error message
    return;
  }

  command.handler.integer(val);
}

static void dispatch_float_cmd(bt_command_t command, const char *param) {
  if (param == NULL) {
    // TODO: Error message
    return;
  }

  char *endPtr;
  float val = strtof(param, &endPtr);
  if (endPtr == param || *endPtr != '\0') {
    // TODO: Parsing error message
    return;
  }

  command.handler.floating(val);
}

static void dispatch_bool_cmd(bt_command_t command, const char *param) {
  if (param == NULL) {
    // TODO: Error message
    return;
  }

  if (strcmp(param, "true") == 0) {
    command.handler.boolean(true);
  } else if (strcmp(param, "false") == 0) {
    command.handler.boolean(false);
  } else {
    // TODO: Parsing error message
  }
}

static void dispatch_string_cmd(bt_command_t command, const char *param) {
  if (param == NULL) {
    // TODO: Error message
    return;
  }

  command.handler.string(param);
}

void bt_run_command(char bt_input[]) {
  command_ctx_t ctx = parse_command(bt_input);

  // Cancel dispatching on empty command id
  if (ctx.command == NULL) {
    return;
  }

  const bt_command_t *command = get_command(ctx.command);
  if (command == NULL) {
    printf("Command not found\n");
    return;
  }

  switch (command->type) {
  case BT_PARAM_NONE:
    dispatch_none_cmd(*command, ctx.param);
    break;
  case BT_PARAM_INT:
    dispatch_int_cmd(*command, ctx.param);
    break;
  case BT_PARAM_FLOAT:
    dispatch_float_cmd(*command, ctx.param);
    break;
  case BT_PARAM_BOOL:
    dispatch_bool_cmd(*command, ctx.param);
    break;
  case BT_PARAM_STRING:
    dispatch_string_cmd(*command, ctx.param);
    break;
  }
}
