// Initializes the Bluetooth UART and polls for commands registered by modules.
#include "hardware/gpio.h"
#include "pico/time.h"

#include "bt_kmn/uart.h"

bt_kmn_uart_config_t btConfig = {
    .baudrate = 9600, .rx_pin = 13, .tx_pin = 12, .uart = uart0
};

void configure_bluetooth_module(void) {
  bt_kmn_uart_at_command("AT+NAME=bt_kmn_test");
  bt_kmn_uart_at_command("AT+PSWD=123");
  bt_kmn_uart_at_command("AT+RESET");
}

int main() {
  gpio_init(PICO_DEFAULT_LED_PIN);
  gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

  bt_kmn_uart_setup(btConfig);

  while (true) {
    bt_kmn_uart_poll();
  }
  return 0;
}
