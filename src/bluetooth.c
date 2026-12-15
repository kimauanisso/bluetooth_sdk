#include "bt_kmn/bluetooth.h"
#include "command_dispatcher.h"

#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "stdbool.h"

#define MAX_COMMAND_SIZE 128

static bluetooth_config_t _config;

void bluetooth_setup(const bluetooth_config_t config) {
  _config = config;
  gpio_init(_config.rx_pin);
  gpio_init(_config.tx_pin);

  gpio_set_function(_config.rx_pin, GPIO_FUNC_UART);
  gpio_set_function(_config.tx_pin, GPIO_FUNC_UART);

  uart_init(_config.uart, _config.baudrate);
}

void bluetooth_at_command(const char *command) {
  uart_puts(_config.uart, command);
  uart_puts(_config.uart, "\r\n");
}

void bluetooth_send_message(const char *message) {
  uart_puts(_config.uart, message);
}

typedef struct {
  int length;
  bool finished;
  bool overflow;
  char buffer[MAX_COMMAND_SIZE];
} bt_command_context_t;

bt_command_context_t ctx = {.length = 0, .overflow = false, .finished = false};

static void reset_ctx() {
  ctx.length = 0;
  ctx.overflow = false;
  ctx.finished = false;
}

static void parse_incoming_byte(void) {
  uint8_t ch = uart_getc(_config.uart);

  // Validate command ending
  bool isCommandEnd = ch == '\0' || ch == '\r' || ch == '\n';
  if (isCommandEnd) {
    if (ctx.overflow) {
      reset_ctx();
    } else if (ctx.length > 0) {
      ctx.buffer[ctx.length++] = '\0';
      ctx.finished = true;
    }
    return;
  }

  // Consume bytes on overflow until command end
  if (ctx.length >= MAX_COMMAND_SIZE - 1) {
    ctx.overflow = true;
    return;
  }

  ctx.buffer[ctx.length++] = ch;
}

void bluetooth_read_message(void) {
  while (uart_is_readable(_config.uart)) {
    parse_incoming_byte();

    if (ctx.finished) {
      bluetooth_send_message("Running command...\n");
      bt_run_command(ctx.buffer);
      reset_ctx();
    }
  }
}
