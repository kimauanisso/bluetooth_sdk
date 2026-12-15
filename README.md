# bt_kmn

A small C library for Raspberry Pi Pico projects that receives commands over
UART from a serial Bluetooth module and dispatches them to application handlers.
The Bluetooth connection itself is managed by the external module.

## Integration

Initialize the [Pico SDK](https://github.com/raspberrypi/pico-sdk) in your
project, then add and link this library:

```cmake
add_subdirectory(bluetooth_sdk)
target_link_libraries(my_firmware PRIVATE bt_kmn)
```

The consuming project chooses and initializes the Pico SDK; this library does
not provide its own copy.

For `PICO_BOARD=pico_w`, a default BTstack configuration is provided in
`include/bt_kmn/btstack_config.h`. To use your own, set
`BT_KMN_BTSTACK_CONFIG_DIR` to a directory containing `btstack_config.h` before
adding the library, or pass it as a CMake cache option:

```bash
cmake -S . -B build -DBT_KMN_BTSTACK_CONFIG_DIR=/path/to/config
```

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

Send `PING\n` through the Bluetooth module to invoke the handler.
`bt_kmn_uart_send()` writes to the configured UART, and
`bt_kmn_uart_at_command()` sends an AT command followed by `\r\n`. AT command
syntax and setup mode depend on the module.

## Command format

- `COMMAND\n`: command without parameters, registered with `BT_COMMAND_VOID`.
- `COMMAND=value\n`: command with a typed parameter.
- `\n`, `\r`, and `\0` terminate a message. Command names are case-sensitive.

The parser splits on the first `=` and preserves additional `=` characters in
the parameter. An empty string parameter is accepted by string handlers;
missing parameters are rejected for typed commands.

Reception accumulates available bytes without waiting for the rest of a message.
The receive buffer accepts up to 127 characters; longer messages are discarded.
Handlers run synchronously during `bt_kmn_uart_poll()` and, like message
transmission, may block.

The Bluetooth connection also receives `[BT]` messages when dispatch starts and
when a handler returns successfully. Invalid commands or parameters produce an
`[ERROR]` message instead of a completion message.

## Command registration

The `BT_COMMAND_VOID`, `BT_COMMAND_INT`, `BT_COMMAND_FLOAT`, `BT_COMMAND_BOOL`,
and `BT_COMMAND_STRING` macros declare static entries in the `BT_COMMANDS`
linker section. Commands can be declared in different application modules; the
linker gathers their entries into a single table. Dispatch searches that table
linearly at runtime, without dynamic allocation.

The command name is the macro argument as written. Handler signatures match
their registered parameter type. String parameters point into the receive
buffer and must be copied if needed after the handler returns.

Command source files must be included in the firmware build. If commands are
packaged in a static library, the linker may not extract object files containing
only registrations unless they are explicitly included. Registration relies on
GCC-compatible section attributes and linker-generated section boundary symbols.

## Example

The standalone example receives `LED_ON` and `LED_OFF` commands:

- `examples/uart/main.c` initializes the LED and UART and reads commands.
- `examples/uart/led_commands.c` registers the LED handlers in a separate module.
- `examples/uart/CMakeLists.txt` configures the example and includes the library.

Build it with a local Pico SDK and the required toolchain:

```bash
cmake -S examples/uart -B build/example -DPICO_SDK_PATH=/path/to/pico-sdk
cmake --build build/example
```

Flash `build/example/bt_kmn_example.uf2`, connect a compatible serial Bluetooth
module to UART0 (TX GPIO 12, RX GPIO 13, 9600 baud), and send `LED_ON\n` or
`LED_OFF\n`. Cross the module's TX/RX connections with the Pico's RX/TX and
check the module's voltage requirements.

## Development

Run the host tests and check or apply formatting:

```bash
./scripts/run-tests.sh
./scripts/check-formatting.sh
./scripts/fix-formatting.sh
```

The formatting scripts require `clang-format` and include tracked and untracked
C/C++ files, excluding ignored files.

## License

[MIT](LICENSE)
