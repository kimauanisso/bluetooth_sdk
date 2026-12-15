// Initializes the Bluetooth UART and polls for commands registered by modules.
#include "hardware/gpio.h"
#include "pico/time.h"

#include "bt_kmn/bluetooth.h"

bluetooth_config_t btConfig = {
    .baudrate = 9600, .rx_pin = 13, .tx_pin = 12, .uart = uart0
};

void configure_bluetooth_module(void) {
  bluetooth_at_command("AT+NAME=bt_kmn_test");
  bluetooth_at_command("AT+PSWD=123");
  bluetooth_at_command("AT+RESET");
}

int main() {
  gpio_init(PICO_DEFAULT_LED_PIN);
  gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

  bluetooth_setup(btConfig);

  while (true) {
    bluetooth_read_message();
  }
  return 0;
}
