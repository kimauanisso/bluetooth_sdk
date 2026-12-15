#include "../src/transports/tx_buffer.h"
#include "test_check.h"

#include <string.h>

int main(void) {
  bt_tx_buffer_t buffer = {0};
  uint8_t *data;
  uint8_t input[BT_TX_BUFFER_SIZE];
  memset(input, 'A', sizeof(input));

  CHECK(bt_tx_buffer_peek(&buffer, &data, 10) == 0, "Buffer starts empty");
  CHECK(bt_tx_buffer_write(&buffer, input, sizeof(input)), "Full buffer fits");
  CHECK(!bt_tx_buffer_write(&buffer, "X", 1), "Full buffer rejects more data");
  CHECK(
      buffer.count == sizeof(input), "Failed write must not change the queue"
  );
  CHECK(bt_tx_buffer_peek(&buffer, &data, 10) == 10, "Peek respects MTU limit");
  CHECK(memcmp(data, input, 10) == 0, "Peek returns queued data");

  bt_tx_buffer_consume(&buffer, 500);
  CHECK(
      bt_tx_buffer_write(&buffer, "hello", 5), "Write wraps after consumption"
  );
  CHECK(
      bt_tx_buffer_peek(&buffer, &data, sizeof(input)) == 12,
      "First span ends at buffer boundary"
  );
  bt_tx_buffer_consume(&buffer, 12);
  CHECK(
      bt_tx_buffer_peek(&buffer, &data, sizeof(input)) == 5,
      "Second span contains wrapped bytes"
  );
  CHECK(memcmp(data, "hello", 5) == 0, "Wrapped bytes preserve order");
  bt_tx_buffer_consume(&buffer, 5);
  CHECK(buffer.count == 0, "Buffer is empty after consumption");

  CHECK(bt_tx_buffer_write(&buffer, "abc", 3), "Write after wrap succeeds");
  bt_tx_buffer_reset(&buffer);
  CHECK(
      buffer.count == 0 && buffer.head == 0 && buffer.tail == 0,
      "Reset discards queued data"
  );
  return EXIT_SUCCESS;
}
