#pragma once

#include "hardware/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct bluetooth_config {
  uart_inst_t *uart;
  uint baudrate;
  uint rx_pin;
  uint tx_pin;
} bluetooth_config_t;

void bluetooth_setup(bluetooth_config_t config);
void bluetooth_at_command(const char *command);

void bluetooth_send_message(const char *message);
void bluetooth_read_message(void);

#ifdef __cplusplus
}
#endif
