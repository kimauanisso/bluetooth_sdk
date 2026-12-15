# bt_kmn

A small C library for Raspberry Pi Pico projects that receives Bluetooth
commands and dispatches them to application handlers. It supports external
serial Bluetooth modules via UART and Bluetooth Classic on the Pico W.

For setup, command types, transport details, and troubleshooting, see the
[wiki](https://github.com/kimauanisso/bluetooth_sdk/wiki).

## Integration

Initialize the [Pico SDK](https://github.com/raspberrypi/pico-sdk) in your
project, then add and link this library:

```cmake
add_subdirectory(bluetooth_sdk)
target_link_libraries(my_firmware PRIVATE bt_kmn)
```

The consuming project chooses and initializes the Pico SDK.

## Basic usage

```c
#include "pico/stdlib.h"
#include "bt_kmn/uart.h"
#include "bt_kmn/commands.h"

static void ping(void) {
    bt_kmn_uart_send("PONG\n");
}

BT_COMMAND_VOID(PING, ping)

int main(void) {
    bt_kmn_uart_config_t config = {
        .uart = uart0,
        .baudrate = 9600,
        .rx_pin = 13,
        .tx_pin = 12,
    };

    bt_kmn_uart_setup(config);

    while (true) {
        bt_kmn_uart_poll();
    }
}
```

Send `PING\n` through the Bluetooth module to invoke the handler. This example
uses UART; see the [wiki's command guide](https://github.com/kimauanisso/bluetooth_sdk/wiki/Commands-and-protocol)
for typed parameters and protocol details.

## Examples

- [UART with an external module](examples/uart/)
- [Pico W Bluetooth Classic](examples/picow_classic/)

See the [installation guide](https://github.com/kimauanisso/bluetooth_sdk/wiki/Installation-and-build)
for build instructions and the [wiki](https://github.com/kimauanisso/bluetooth_sdk/wiki)
for transport configuration and limitations.

## Development

Run the host tests and check or apply formatting:

```bash
./scripts/run-tests.sh
./scripts/check-formatting.sh
./scripts/fix-formatting.sh
```

## License

[MIT](LICENSE)
