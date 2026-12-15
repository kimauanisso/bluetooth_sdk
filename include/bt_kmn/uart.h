#pragma once

#include "hardware/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uart_inst_t *uart;
  uint baudrate;
  uint rx_pin;
  uint tx_pin;
} bt_kmn_uart_config_t;

void bt_kmn_uart_setup(bt_kmn_uart_config_t config);
void bt_kmn_uart_at_command(const char *command);

void bt_kmn_uart_send(const char *message);
void bt_kmn_uart_poll(void);

#ifdef __cplusplus
}
#endif
