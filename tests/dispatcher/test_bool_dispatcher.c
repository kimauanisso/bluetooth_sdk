#include "../../include/bt_kmn/commands.h"
#include "dispatcher_test.h"

static int calls;
static bool bool_value;
static void on_bool(bool value) {
  calls++;
  bool_value = value;
}
BT_COMMAND_BOOL(ENABLED, on_bool)

static void true_value(void) {
  dispatch("ENABLED=true");
  CHECK(calls == 1 && bool_value, "Expected true");
}
static void false_value(void) {
  dispatch("ENABLED=false");
  CHECK(calls == 1 && !bool_value, "Expected false");
}
static void missing(void) {
  dispatch("ENABLED");
  CHECK(calls == 0, "Boolean command must reject a missing parameter");
}
static void empty(void) {
  dispatch("ENABLED=");
  CHECK(calls == 0, "Boolean command must reject an empty parameter");
}
static void uppercase(void) {
  dispatch("ENABLED=TRUE");
  CHECK(calls == 0, "Boolean command must reject uppercase input");
}
static void numeric(void) {
  dispatch("ENABLED=1");
  CHECK(calls == 0, "Boolean command must reject numeric input");
}

const dispatcher_test_t bool_tests[] = {
    {"bool_true", true_value},
    {"bool_false", false_value},
    {"bool_missing", missing},
    {"bool_empty", empty},
    {"bool_uppercase", uppercase},
    {"bool_numeric", numeric},
    {NULL, NULL},
};
