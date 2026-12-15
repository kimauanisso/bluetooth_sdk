#include "dispatcher_test.h"
#include "../../src/command_dispatcher.h"

#include <string.h>

// The dispatcher is tested without the Bluetooth transport.
void bt_log_error(const char *message) { (void)message; }

void dispatch(const char *input) {
  // The dispatcher modifies the input, so provide a writable copy.
  char buffer[128];
  CHECK(strlen(input) < sizeof(buffer), "Test input exceeds buffer");
  strcpy(buffer, input);
  bt_run_command(buffer);
}

int main(int argc, char **argv) {
  const dispatcher_test_t *groups[] = {void_tests, int_tests,    float_tests,
                                       bool_tests, string_tests, invalid_tests};
  CHECK(argc == 2, "Expected a test case name");
  for (size_t i = 0; i < sizeof(groups) / sizeof(groups[0]); i++) {
    for (const dispatcher_test_t *test = groups[i]; test->name != NULL;
         test++) {
      if (strcmp(argv[1], test->name) == 0) {
        test->run();
        return EXIT_SUCCESS;
      }
    }
  }
  fprintf(stderr, "Unknown test case: %s\n", argv[1]);
  return EXIT_FAILURE;
}
