#pragma once
#include <stdbool.h>

/** @brief Parameter type expected by a registered command handler. */
typedef enum {
  BT_PARAM_NONE,
  BT_PARAM_INT,
  BT_PARAM_FLOAT,
  BT_PARAM_BOOL,
  BT_PARAM_STRING,
} bt_param_type_t;

/** @brief Handler signatures supported by the command dispatcher. */
typedef union {
  void (*none)(void);
  void (*string)(const char *val);
  void (*integer)(int val);
  void (*floating)(float val);
  void (*boolean)(bool val);
} bt_command_handler_t;

/** @brief Command entry collected in the BT_COMMANDS linker section. */
typedef struct bt_command {
  char *id;
  bt_param_type_t type;
  bt_command_handler_t handler;
} bt_command_t;

#define CONCAT(a, b) a##b

// clang-format off
#define BT_COMMAND_REGISTER(command_id, command_handler, param_type, member)\
  __attribute__((used))                                                       \
  __attribute__((section("BT_COMMANDS")))                                     \
  __attribute__((aligned(__alignof__(bt_command_t))))                         \
  static const bt_command_t CONCAT(__bt_command_, command_id) = {           \
      .id= #command_id,                                               \
      .type = param_type,                                                     \
      .handler = { .member = command_handler }                                 \
  };

/** @brief Register a command with a handler of type `void handler(void)`. */
#define BT_COMMAND_VOID(name, handler)   BT_COMMAND_REGISTER(name, handler, BT_PARAM_NONE, none)
/** @brief Register a command with a handler of type `void handler(int)`. */
#define BT_COMMAND_INT(name, handler)    BT_COMMAND_REGISTER(name, handler, BT_PARAM_INT, integer)
/** @brief Register a command with a handler of type `void handler(float)`. */
#define BT_COMMAND_FLOAT(name, handler)  BT_COMMAND_REGISTER(name, handler, BT_PARAM_FLOAT, floating)
/** @brief Register a command with a handler of type `void handler(bool)`. */
#define BT_COMMAND_BOOL(name, handler)   BT_COMMAND_REGISTER(name, handler, BT_PARAM_BOOL, boolean)
/** @brief Register a command with a `void handler(const char *)` handler.
 *  @note The parameter points into the receive buffer; copy it if needed later.
 */
#define BT_COMMAND_STRING(name, handler) BT_COMMAND_REGISTER(name, handler, BT_PARAM_STRING, string)

/** @brief Alias for BT_COMMAND_STRING. */
#define BT_COMMAND(name, handler) BT_COMMAND_STRING(name, handler)
// clang-format on
