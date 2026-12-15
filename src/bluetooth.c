#include "bt_kmn/bluetooth.h"
#include "bt_kmn/commands.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "stdbool.h"

#define MAX_COMMAND_SIZE 128

static BluetoothConfig _config;

void Bluetooth_Setup(const BluetoothConfig config) {
  _config = config;
  gpio_init(_config.rx_pin);
  gpio_init(_config.tx_pin);

  gpio_set_function(_config.rx_pin, GPIO_FUNC_UART);
  gpio_set_function(_config.tx_pin, GPIO_FUNC_UART);

  uart_init(_config.uart, _config.baudrate);
}

void Bluetooth_InterruptInit(irq_handler_t handler) {
  const int irq = _config.uart == uart0 ? UART0_IRQ : UART1_IRQ;
  irq_set_exclusive_handler(irq, handler);
  irq_set_enabled(irq, true);
}

void Bluetooth_AtCommand(const char *command) {
  uart_puts(_config.uart, command);
  uart_puts(_config.uart, "\r\n");
}

void Bluetooth_SendMessage(const char *message) {
  uart_puts(_config.uart, message);
}

typedef struct {
  int length;
  bool finished;
  bool overflow;
  char buffer[MAX_COMMAND_SIZE];
} command_ctx_t;

command_ctx_t ctx = {.length = 0, .overflow = false, .finished = false};

static void reset_ctx() {
  ctx.length = 0;
  ctx.overflow = false;
  ctx.finished = false;
}

static void parse_incomming_byte() {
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

void Bluetooth_ReadMessage() {
  while (uart_is_readable(_config.uart)) {
    parse_incomming_byte();

    if (ctx.finished) {
      Bluetooth_SendMessage("Running command...\n");
      __run_command(ctx.buffer);
      reset_ctx();
    }
  }
}
