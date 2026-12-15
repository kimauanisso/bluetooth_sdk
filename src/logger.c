#include "logger.h"
#include "bt_kmn/bluetooth.h"

static void write_log(const char *level, const char *message) {
  bluetooth_send_message(level);
  bluetooth_send_message(" ");
  bluetooth_send_message(message);
  bluetooth_send_message("\n");
}

void bt_log(const char *message) { write_log("[BT]", message); }
void bt_log_error(const char *message) { write_log("[ERROR]", message); }
