#pragma once

#include "../test_check.h"

#include <stdbool.h>
#include <stddef.h>

void dispatch(const char *input);

typedef struct {
  const char *name;
  void (*run)(void);
} dispatcher_test_t;

extern const dispatcher_test_t void_tests[];
extern const dispatcher_test_t int_tests[];
extern const dispatcher_test_t float_tests[];
extern const dispatcher_test_t bool_tests[];
extern const dispatcher_test_t string_tests[];
extern const dispatcher_test_t invalid_tests[];
