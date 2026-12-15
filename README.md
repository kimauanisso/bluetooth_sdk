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

## Basic usage

```c
#include "pico/stdlib.h"
#include "bt_kmn/bluetooth.h"
#include "bt_kmn/commands.h"

static void ping(const char *params) {
    (void)params;
    bluetooth_send_message("PONG\n");
}

BT_COMMAND(PING, ping)

int main(void) {
    bluetooth_config_t config = {
        .uart = uart0,
        .baudrate = 9600,
        .rx_pin = 13,
        .tx_pin = 12,
    };

    bluetooth_setup(config);

    while (true) {
        bluetooth_read_message();
    }
}
```

Send `PING\n` through the Bluetooth module to invoke the handler.
`bluetooth_send_message()` writes to the configured UART, and
`bluetooth_at_command()` sends an AT command followed by `\r\n`. AT command
syntax and setup mode depend on the module.

## Command format

- `COMMAND\n`: command without parameters; the handler receives `NULL`.
- `COMMAND=value\n`: command with a parameter string.
- `\n`, `\r`, and `\0` terminate a message. Command names are case-sensitive.

The parser splits on `=` using `strtok()`: additional `=` characters are not
preserved in the parameter string, and empty parameters are treated as absent.

Reception accumulates available bytes without waiting for the rest of a message.
The receive buffer accepts up to 127 characters; longer messages are discarded.
Handlers run synchronously during `bluetooth_read_message()` and, like message
transmission, may block.

The Bluetooth connection also receives `[BT]` messages when dispatch starts and
when a handler returns successfully. Invalid commands or parameters produce an
`[ERROR]` message instead of a completion message.

## Command registration

`BT_COMMAND(name, handler)` declares a static entry in the `BT_COMMANDS`
linker section. Commands can be declared in different application modules; the
linker gathers their entries into a single table. Dispatch searches that table
linearly at runtime, without dynamic allocation.

The command name is the macro argument as written. Handlers have the signature
`void handler(const char *params)`. The parameter points into the receive buffer
and must be copied if it is needed after the handler returns.

Command source files must be included in the firmware build. If commands are
packaged in a static library, the linker may not extract object files containing
only registrations unless they are explicitly included. Registration relies on
GCC-compatible section attributes and linker-generated section boundary symbols.

## Example

The standalone example receives `LED_ON` and `LED_OFF` commands:

- `examples/main.c` initializes the LED and UART and reads commands.
- `examples/led_commands.c` registers the LED handlers in a separate module.
- `examples/CMakeLists.txt` configures the example and includes the library.

Build it with a local Pico SDK and the required toolchain:

```bash
cmake -S examples -B build/example -DPICO_SDK_PATH=/path/to/pico-sdk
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
