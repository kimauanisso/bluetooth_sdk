#include "logger.h"
#include "bt_kmn/uart.h"

static void write_log(const char *level, const char *message) {
  bt_kmn_uart_send(level);
  bt_kmn_uart_send(" ");
  bt_kmn_uart_send(message);
  bt_kmn_uart_send("\n");
}

void bt_log(const char *message) { write_log("[BT]", message); }
void bt_log_error(const char *message) { write_log("[ERROR]", message); }
