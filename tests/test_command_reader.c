#include "../src/command_reader.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      fprintf(                                                                 \
          stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #condition  \
      );                                                                       \
      exit(EXIT_FAILURE);                                                      \
    }                                                                          \
  } while (0)

// Feeding non-terminator bytes must never produce a command.
static void feed_partial(const char *text) {
  while (*text != '\0') {
    CHECK(command_reader_feed(*text++) == NULL);
  }
}

static void expect_command(char terminator, const char *expected) {
  const char *command = command_reader_feed(terminator);
  CHECK(command != NULL);
  CHECK(strcmp(command, expected) == 0);
}

static void test_valid(void) {
  command_reader_reset();

  // A command can arrive in fragments and is returned only at its terminator.
  feed_partial("LED_");
  feed_partial("ON");
  expect_command('\n', "LED_ON");

  // CRLF produces one command; NUL is also a supported terminator.
  feed_partial("SPEED=100");
  expect_command('\r', "SPEED=100");
  CHECK(command_reader_feed('\n') == NULL);
  feed_partial("PING");
  expect_command('\0', "PING");

  // The next command can start immediately after the previous one.
  feed_partial("A");
  expect_command('\n', "A");
  feed_partial("B");
  expect_command('\n', "B");
}

static void test_empty(void) {
  command_reader_reset();

  // Empty messages must not prevent a subsequent valid command.
  CHECK(command_reader_feed('\n') == NULL);
  CHECK(command_reader_feed('\r') == NULL);
  CHECK(command_reader_feed('\0') == NULL);
  CHECK(command_reader_feed('\n') == NULL);
  feed_partial("OK");
  expect_command('\n', "OK");
}

static void test_overflow(void) {
  // Discard an oversized message through its terminator.
  command_reader_reset();
  for (size_t i = 0; i < COMMAND_READER_BUFFER_SIZE + 50; i++) {
    CHECK(command_reader_feed('X') == NULL);
  }
  CHECK(command_reader_feed('\n') == NULL);
  feed_partial("OK");
  expect_command('\n', "OK");

  // Even one byte beyond the maximum causes the entire command to be discarded.
  command_reader_reset();
  for (size_t i = 0; i < COMMAND_READER_BUFFER_SIZE; i++) {
    CHECK(command_reader_feed('Y') == NULL);
  }
  CHECK(command_reader_feed('\n') == NULL);
  CHECK(command_reader_feed('\n') == NULL);
  feed_partial("RECOVERED");
  expect_command('\r', "RECOVERED");
}

static void test_reset(void) {
  command_reader_reset();

  // Reset discards a partial command.
  feed_partial("OLD");
  command_reader_reset();
  CHECK(command_reader_feed('\n') == NULL);
  feed_partial("NEW");
  expect_command('\n', "NEW");

  // Reset also clears an active overflow state.
  for (size_t i = 0; i < COMMAND_READER_BUFFER_SIZE; i++) {
    CHECK(command_reader_feed('Z') == NULL);
  }
  command_reader_reset();
  feed_partial("RESET");
  expect_command('\n', "RESET");
}

int main(int argc, char **argv) {
  CHECK(argc == 2);
  if (strcmp(argv[1], "valid") == 0) {
    test_valid();
  } else if (strcmp(argv[1], "empty") == 0) {
    test_empty();
  } else if (strcmp(argv[1], "overflow") == 0) {
    test_overflow();
  } else if (strcmp(argv[1], "reset") == 0) {
    test_reset();
  } else {
    fprintf(stderr, "Unknown test case: %s\n", argv[1]);
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
