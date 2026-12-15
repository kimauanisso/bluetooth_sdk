#include "bt_kmn/uart.h"
#include "../command_dispatcher.h"
#include "../command_reader.h"
#include "../logger.h"

#include "hardware/gpio.h"
#include "hardware/uart.h"
#include <stddef.h>

static bt_kmn_uart_config_t _config;

void bt_kmn_uart_setup(const bt_kmn_uart_config_t config) {
  _config = config;
  command_reader_reset();
  gpio_init(_config.rx_pin);
  gpio_init(_config.tx_pin);

  gpio_set_function(_config.rx_pin, GPIO_FUNC_UART);
  gpio_set_function(_config.tx_pin, GPIO_FUNC_UART);

  uart_init(_config.uart, _config.baudrate);
  bt_set_log_callback(bt_kmn_uart_send);
}

void bt_kmn_uart_at_command(const char *command) {
  uart_puts(_config.uart, command);
  uart_puts(_config.uart, "\r\n");
}

void bt_kmn_uart_send(const char *message) { uart_puts(_config.uart, message); }

void bt_kmn_uart_poll(void) {
  while (uart_is_readable(_config.uart)) {
    char ch = uart_getc(_config.uart);
    char *command = command_reader_feed(ch);

    if (command != NULL) {
      bt_log("Running command...");
      bool success = bt_run_command(command);
      if (success) {
        bt_log("Command completed.");
      }
    }
  }
}
