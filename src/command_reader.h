#pragma once

#define COMMAND_READER_BUFFER_SIZE 128

void command_reader_reset(void);

// Returns a mutable command valid until the reader is fed another byte.
// Returns NULL if the byte does not complete a valid, nonempty command.
char *command_reader_feed(char ch);
