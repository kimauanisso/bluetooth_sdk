#include "logger.h"
#include <stdio.h>

static bt_log_callback log_callback = NULL;

void bt_set_log_callback(bt_log_callback callback) { log_callback = callback; }

static void write_log(const char *level, const char *message) {
  if (log_callback == NULL) {
    return;
  }

  char buf[128];
  snprintf(buf, 128, "%s %s\n", level, message);
  log_callback(buf);
}

void bt_log(const char *message) { write_log("[BT]", message); }
void bt_log_error(const char *message) { write_log("[ERROR]", message); }
