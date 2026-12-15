#include "../../include/bt_kmn/commands.h"
#include "dispatcher_test.h"

static int calls;
static void on_recovery(void) { calls++; }
BT_COMMAND_VOID(RECOVER, on_recovery)

static void empty(void) {
  dispatch("");
  CHECK(calls == 0, "Empty command must not invoke a handler");
}
static void missing_name(void) {
  dispatch("=value");
  CHECK(calls == 0, "Missing name must not invoke a handler");
}
static void only_separator(void) {
  dispatch("=");
  CHECK(calls == 0, "Separator alone must not invoke a handler");
}
static void unknown(void) {
  dispatch("UNKNOWN");
  CHECK(calls == 0, "Unknown command must not invoke a handler");
}
static void wrong_case(void) {
  dispatch("recover");
  CHECK(calls == 0, "Command names must be case-sensitive");
}
static void then_valid(void) {
  dispatch("=value");
  CHECK(calls == 0, "Invalid input must not invoke a handler");
  dispatch("RECOVER");
  CHECK(calls == 1, "Valid command must work after invalid input");
}

const dispatcher_test_t invalid_tests[] = {
    {"invalid_empty", empty},
    {"invalid_missing_name", missing_name},
    {"invalid_only_separator", only_separator},
    {"invalid_unknown", unknown},
    {"invalid_case", wrong_case},
    {"invalid_then_valid", then_valid},
    {NULL, NULL},
};
