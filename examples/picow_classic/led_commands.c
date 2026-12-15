// Registers commands that control the board's default LED.
#include "bt_kmn/commands.h"
#include "pico/cyw43_arch.h"

static void led_on(void) { cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1); }

static void led_off(void) { cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0); }

BT_COMMAND_VOID(LED_ON, led_on)
BT_COMMAND_VOID(LED_OFF, led_off)
