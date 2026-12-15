#include "tx_buffer.h"

#include <string.h>

void bt_tx_buffer_reset(bt_tx_buffer_t *buffer) {
  buffer->head = 0;
  buffer->tail = 0;
  buffer->count = 0;
}

bool bt_tx_buffer_write(
    bt_tx_buffer_t *buffer, const void *data, size_t length
) {
  if (length > sizeof(buffer->data) - buffer->count) {
    return false;
  }

  if (length == 0) {
    return true;
  }

  // A wrapped write has one span at the end and another at the start.
  size_t first = sizeof(buffer->data) - buffer->head;
  if (first > length) {
    first = length;
  }
  memcpy(buffer->data + buffer->head, data, first);
  if (length > first) {
    memcpy(buffer->data, (const uint8_t *)data + first, length - first);
  }
  buffer->head = (buffer->head + length) % sizeof(buffer->data);
  buffer->count += length;
  return true;
}

size_t bt_tx_buffer_peek(bt_tx_buffer_t *buffer, uint8_t **data, size_t limit) {
  *data = buffer->data + buffer->tail;
  size_t length = sizeof(buffer->data) - buffer->tail;
  if (length > buffer->count) {
    length = buffer->count;
  }
  if (length > limit) {
    length = limit;
  }
  return length;
}

void bt_tx_buffer_consume(bt_tx_buffer_t *buffer, size_t length) {
  if (length > buffer->count) {
    length = buffer->count;
  }
  buffer->tail = (buffer->tail + length) % sizeof(buffer->data);
  buffer->count -= length;
}
