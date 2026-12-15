// Registers commands that control the board's default LED.
#include "bt_kmn/commands.h"
#include "hardware/gpio.h"

static void led_on(const char *params) {
  (void)params;
  gpio_put(PICO_DEFAULT_LED_PIN, 1);
}

static void led_off(const char *params) {
  (void)params;
  gpio_put(PICO_DEFAULT_LED_PIN, 0);
}

BT_COMMAND(LED_ON, led_on)
BT_COMMAND(LED_OFF, led_off)
