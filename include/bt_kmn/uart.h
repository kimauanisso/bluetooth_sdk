#pragma once

#include "hardware/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Configuration for an external serial Bluetooth module. */
typedef struct {
  uart_inst_t *uart; /**< Pico SDK UART instance. */
  uint baudrate;     /**< UART baud rate, in bits per second. */
  uint rx_pin;       /**< Pico GPIO connected to the module's TX. */
  uint tx_pin;       /**< Pico GPIO connected to the module's RX. */
} bt_kmn_uart_config_t;

/**
 * @brief Initialize the UART transport and register it as the log destination.
 * @param config UART instance, baud rate, and GPIO pins.
 * @note This resets any partially received command.
 */
void bt_kmn_uart_setup(bt_kmn_uart_config_t config);

/**
 * @brief Send an AT command followed by CRLF to the external module.
 * @param command NUL-terminated command without the appended CRLF.
 * @note AT syntax and configuration mode depend on the module.
 */
void bt_kmn_uart_at_command(const char *command);

/**
 * @brief Send a NUL-terminated message over UART.
 * @param message Message to send; no terminator is appended.
 * @note Transmission may block.
 */
void bt_kmn_uart_send(const char *message);

/**
 * @brief Read available UART bytes and dispatch complete commands.
 * @note Handlers run synchronously and may block this call.
 */
void bt_kmn_uart_poll(void);

#ifdef __cplusplus
}
#endif
