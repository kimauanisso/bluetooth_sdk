#include "../../include/bt_kmn/commands.h"
#include "dispatcher_test.h"

static int calls;
static void on_void(void) { calls++; }
BT_COMMAND_VOID(PING, on_void)

static void no_parameter(void) {
  dispatch("PING");
  CHECK(calls == 1, "Void command without parameter must run");
}
static void with_parameter(void) {
  dispatch("PING=value");
  CHECK(calls == 0, "Void command must reject a parameter");
}
static void empty_parameter(void) {
  dispatch("PING=");
  CHECK(calls == 0, "Void command must reject an empty parameter");
}

const dispatcher_test_t void_tests[] = {
    {"void_no_parameter", no_parameter},
    {"void_with_parameter", with_parameter},
    {"void_empty_parameter", empty_parameter},
    {NULL, NULL},
};
