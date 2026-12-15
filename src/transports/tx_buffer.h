#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BT_TX_BUFFER_SIZE 512

// Fixed-capacity byte queue. head is the next write position, tail is the
// next read position, and count distinguishes a full queue from an empty one.
// Callers must serialize access; this type does not provide synchronization.
typedef struct {
  uint8_t data[BT_TX_BUFFER_SIZE];
  size_t head;
  size_t tail;
  size_t count;
} bt_tx_buffer_t;

// Discard all queued bytes. The buffer must be zero-initialized or reset before
// use.
void bt_tx_buffer_reset(bt_tx_buffer_t *buffer);

// Copy all bytes into the queue, wrapping as needed. If they do not all fit,
// return false without changing the queue; a zero-length write succeeds.
bool bt_tx_buffer_write(
    bt_tx_buffer_t *buffer, const void *data, size_t length
);

// Return the next contiguous span, limited by both queued bytes and limit.
// *data points into the queue and is only usable while that span is not
// consumed, reset or overwritten. A wrapped queue may require multiple peeks.
size_t bt_tx_buffer_peek(bt_tx_buffer_t *buffer, uint8_t **data, size_t limit);

// Remove up to length bytes from the front; excess length is ignored.
void bt_tx_buffer_consume(bt_tx_buffer_t *buffer, size_t length);
