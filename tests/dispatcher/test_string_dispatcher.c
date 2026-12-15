#include "../../include/bt_kmn/commands.h"
#include "dispatcher_test.h"

#include <string.h>

static int calls;
static char string_value[128];
static void on_string(const char *value) {
  calls++;
  snprintf(string_value, sizeof(string_value), "%s", value);
}
BT_COMMAND_STRING(NAME, on_string)

static void value(void) {
  dispatch("NAME=robot");
  CHECK(calls == 1 && strcmp(string_value, "robot") == 0, "Expected string");
}
static void separator(void) {
  dispatch("NAME=a=b");
  CHECK(
      calls == 1 && strcmp(string_value, "a=b") == 0,
      "Additional separators must be preserved"
  );
}
static void empty(void) {
  dispatch("NAME=");
  CHECK(calls == 1 && strcmp(string_value, "") == 0, "Expected empty string");
}
static void missing(void) {
  dispatch("NAME");
  CHECK(calls == 0, "String command must reject a missing parameter");
}

const dispatcher_test_t string_tests[] = {
    {"string_value", value},
    {"string_separator", separator},
    {"string_empty", empty},
    {"string_missing", missing},
    {NULL, NULL},
};
