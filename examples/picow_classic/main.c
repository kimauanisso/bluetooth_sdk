#include "bt_kmn/picow_classic.h"
#include <pico/stdlib.h>
#include <stdio.h>

static bt_kmn_picow_classic_config_t config = {
    .serviceName = "KMN bluetooth SDK"
};

int main() {
  stdio_init_all();
  bt_kmn_picow_classic_setup(config);

  while (true) {
    tight_loop_contents();
  }

  return 0;
}
