#pragma once

typedef struct {
  const char *serviceName;
  const char *pin;
} bt_kmn_picow_classic_config_t;

#ifdef __cplusplus
extern "C" {
#endif

void bt_kmn_picow_classic_setup(bt_kmn_picow_classic_config_t config);

// Call from the BTstack execution context. Messages are copied into a bounded
// queue and discarded if disconnected or if the entire message does not fit.
void bt_kmn_picow_classic_send(const char *message);

#ifdef __cplusplus
}
#endif
