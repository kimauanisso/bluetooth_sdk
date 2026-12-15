#include "command_reader.h"

#include <stdbool.h>
#include <stddef.h>

static struct {
  size_t length;
  bool overflow;
  char buffer[COMMAND_READER_BUFFER_SIZE];
} ctx;

void command_reader_reset(void) {
  ctx.length = 0;
  ctx.overflow = false;
}

char *command_reader_feed(char ch) {
  if (ch == '\0' || ch == '\r' || ch == '\n') {
    if (ctx.overflow) {
      command_reader_reset();
    } else if (ctx.length > 0) {
      ctx.buffer[ctx.length] = '\0';
      command_reader_reset();
      return ctx.buffer;
    }
    return NULL;
  }

  if (ctx.length >= sizeof(ctx.buffer) - 1) {
    ctx.overflow = true;
    return NULL;
  }

  ctx.buffer[ctx.length++] = ch;
  return NULL;
}
