#include "bt_kmn/bluetooth.h"
#include "command_dispatcher.h"
#include "command_reader.h"
#include "logger.h"

#include "hardware/gpio.h"
#include "hardware/uart.h"
#include <stddef.h>

static bluetooth_config_t _config;

void bluetooth_setup(const bluetooth_config_t config) {
  _config = config;
  command_reader_reset();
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

void bluetooth_read_message(void) {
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
