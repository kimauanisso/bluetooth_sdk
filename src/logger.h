#pragma once

typedef void (*bt_log_callback)(const char *msg);

void bt_set_log_callback(bt_log_callback callback);

void bt_log(const char *message);
void bt_log_error(const char *message);
