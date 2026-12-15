#include "../../include/bt_kmn/commands.h"
#include "dispatcher_test.h"

static int calls;
static int int_value;
static void on_int(int value) {
  calls++;
  int_value = value;
}
BT_COMMAND_INT(SPEED, on_int)

static void negative(void) {
  dispatch("SPEED=-123");
  CHECK(calls == 1 && int_value == -123, "Expected negative integer");
}
static void zero(void) {
  dispatch("SPEED=0");
  CHECK(calls == 1 && int_value == 0, "Expected zero");
}
static void missing(void) {
  dispatch("SPEED");
  CHECK(calls == 0, "Integer command must reject a missing parameter");
}
static void empty(void) {
  dispatch("SPEED=");
  CHECK(calls == 0, "Integer command must reject an empty parameter");
}
static void nonnumeric(void) {
  dispatch("SPEED=abc");
  CHECK(calls == 0, "Integer command must reject nonnumeric input");
}
static void partial(void) {
  dispatch("SPEED=12abc");
  CHECK(calls == 0, "Integer command must reject trailing characters");
}

const dispatcher_test_t int_tests[] = {
    {"int_negative", negative},
    {"int_zero", zero},
    {"int_missing", missing},
    {"int_empty", empty},
    {"int_nonnumeric", nonnumeric},
    {"int_partial", partial},
    {NULL, NULL},
};
