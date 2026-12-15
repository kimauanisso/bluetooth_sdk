#pragma once

#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition, message)                                              \
  do {                                                                         \
    if (!(condition)) {                                                        \
      fprintf(                                                                 \
          stderr, "%s:%d: %s (%s)\n", __FILE__, __LINE__, message, #condition  \
      );                                                                       \
      exit(EXIT_FAILURE);                                                      \
    }                                                                          \
  } while (0)
