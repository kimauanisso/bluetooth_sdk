#include "../src/command_reader.h"
#include "test_check.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Feeding non-terminator bytes must never produce a command.
static void feed_partial(const char *text) {
  while (*text != '\0') {
    CHECK(command_reader_feed(*text++) == NULL, "Unexpected complete command");
  }
}

static void expect_command(char terminator, const char *expected) {
  const char *command = command_reader_feed(terminator);
  CHECK(command != NULL, "Expected a complete command");
  CHECK(strcmp(command, expected) == 0, "Unexpected command content");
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
  CHECK(command_reader_feed('\n') == NULL, "LF after CR must be ignored");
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
  CHECK(command_reader_feed('\n') == NULL, "Empty LF must be ignored");
  CHECK(command_reader_feed('\r') == NULL, "Empty CR must be ignored");
  CHECK(command_reader_feed('\0') == NULL, "Empty NUL must be ignored");
  CHECK(command_reader_feed('\n') == NULL, "Repeated LF must be ignored");
  feed_partial("OK");
  expect_command('\n', "OK");
}

static void test_overflow(void) {
  // Discard an oversized message through its terminator.
  command_reader_reset();
  for (size_t i = 0; i < COMMAND_READER_BUFFER_SIZE + 50; i++) {
    CHECK(
        command_reader_feed('X') == NULL, "Overflow must not produce a command"
    );
  }
  CHECK(
      command_reader_feed('\n') == NULL, "Overflowed command must be discarded"
  );
  feed_partial("OK");
  expect_command('\n', "OK");

  // Even one byte beyond the maximum causes the entire command to be discarded.
  command_reader_reset();
  for (size_t i = 0; i < COMMAND_READER_BUFFER_SIZE; i++) {
    CHECK(
        command_reader_feed('Y') == NULL, "Overflow must not produce a command"
    );
  }
  CHECK(
      command_reader_feed('\n') == NULL, "Overflowed command must be discarded"
  );
  CHECK(command_reader_feed('\n') == NULL, "Empty terminator must be ignored");
  feed_partial("RECOVERED");
  expect_command('\r', "RECOVERED");
}

static void test_reset(void) {
  command_reader_reset();

  // Reset discards a partial command.
  feed_partial("OLD");
  command_reader_reset();
  CHECK(
      command_reader_feed('\n') == NULL,
      "Reset must discard the partial command"
  );
  feed_partial("NEW");
  expect_command('\n', "NEW");

  // Reset also clears an active overflow state.
  for (size_t i = 0; i < COMMAND_READER_BUFFER_SIZE; i++) {
    CHECK(
        command_reader_feed('Z') == NULL, "Overflow must not produce a command"
    );
  }
  command_reader_reset();
  feed_partial("RESET");
  expect_command('\n', "RESET");
}

int main(int argc, char **argv) {
  CHECK(argc == 2, "Expected a test case name");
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
