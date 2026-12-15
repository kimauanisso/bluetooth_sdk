#pragma once

/** @brief Configuration for the Pico W Bluetooth Classic transport. */
typedef struct {
  const char *serviceName;
  const char *pin;
} bt_kmn_picow_classic_config_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize CYW43 and start the Bluetooth Classic RFCOMM service.
 * @param config Local name and legacy pairing PIN.
 * @note Both strings must remain valid while the transport is in use. The PIN
 *       must not be NULL and must contain no more than 16 bytes.
 * @note The current implementation does not report initialization failures.
 */
void bt_kmn_picow_classic_setup(bt_kmn_picow_classic_config_t config);

/**
 * @brief Queue a NUL-terminated message for RFCOMM transmission.
 * @param message Message to copy into the transmit queue.
 * @note Call from the BTstack execution context. Messages are discarded if
 *       disconnected or if the entire message does not fit in the queue.
 * @note This function does not confirm delivery.
 */
void bt_kmn_picow_classic_send(const char *message);

#ifdef __cplusplus
}
#endif
