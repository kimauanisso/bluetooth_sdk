#include "../../include/bt_kmn/commands.h"
#include "dispatcher_test.h"

static int calls;
static float float_value;
static void on_float(float value) {
  calls++;
  float_value = value;
}
BT_COMMAND_FLOAT(GAIN, on_float)

static void positive(void) {
  dispatch("GAIN=1.5");
  CHECK(calls == 1 && float_value == 1.5f, "Expected positive float");
}
static void negative(void) {
  dispatch("GAIN=-0.25");
  CHECK(calls == 1 && float_value == -0.25f, "Expected negative float");
}
static void missing(void) {
  dispatch("GAIN");
  CHECK(calls == 0, "Float command must reject a missing parameter");
}
static void empty(void) {
  dispatch("GAIN=");
  CHECK(calls == 0, "Float command must reject an empty parameter");
}
static void nonnumeric(void) {
  dispatch("GAIN=abc");
  CHECK(calls == 0, "Float command must reject nonnumeric input");
}
static void partial(void) {
  dispatch("GAIN=1.5abc");
  CHECK(calls == 0, "Float command must reject trailing characters");
}

const dispatcher_test_t float_tests[] = {
    {"float_positive", positive},
    {"float_negative", negative},
    {"float_missing", missing},
    {"float_empty", empty},
    {"float_nonnumeric", nonnumeric},
    {"float_partial", partial},
    {NULL, NULL},
};
