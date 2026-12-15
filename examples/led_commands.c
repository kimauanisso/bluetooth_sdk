// Registers commands that control the board's default LED.
#include "bt_kmn/commands.h"
#include "hardware/gpio.h"

static void led_on(void) {
  gpio_put(PICO_DEFAULT_LED_PIN, 1);
}

static void led_off(void) {
  gpio_put(PICO_DEFAULT_LED_PIN, 0);
}

BT_COMMAND_VOID(LED_ON, led_on)
BT_COMMAND_VOID(LED_OFF, led_off)
