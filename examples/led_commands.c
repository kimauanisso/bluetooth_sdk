// Registers commands that control the board's default LED.
#include "bt_kmn/commands.h"
#include "hardware/gpio.h"

BT_COMMAND_DEFINE(LED_ON) {
  (void)params;
  gpio_put(PICO_DEFAULT_LED_PIN, 1);
}

BT_COMMAND_DEFINE(LED_OFF) {
  (void)params;
  gpio_put(PICO_DEFAULT_LED_PIN, 0);
}
