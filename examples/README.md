# Examples

Start with the [button/LED walkthrough](../docs/walkthrough.md). To prepare the Arduino
examples in a writable project directory:

```sh
ros2 run r2s_gen r2s-arduino library --out firmware/ros2serial
```

The installed examples use short Arduino sketch names such as `button_led`;
the repository names them `arduino_button_led`. Each installed Arduino sketch directory
contains an `.ino` of the same name. Copy a sketch out of the library before adapting it.

The release ZIP installs the same way through the IDE's
`Sketch > Include Library > Add .ZIP Library`, and its sketches then appear
under `File > Examples > ros2serial`. It ships the sketches the library
configures completely, so they compile with no build properties; the action,
service and custom-type sketches need a feature flag each and stay out of the
ZIP. Nothing else needs configuring: the library carries its own
`r2s_config.h` limits ([firmware](../docs/firmware.md)).

| Sketch | MCU publishes | MCU subscribes | Purpose |
| --- | --- | --- | --- |
| `button_led` | `button` (Bool) | `led` (Bool) | Bidirectional first connection |
| `hello` | `chatter` (String) | | Bounded text |
| `blink` | | `led` (Bool) | Drive an output |
| `button` | `button` (Bool) | | Debounced input changes |
| `servo` | | `servo` (Float32) | Command an actuator |
| `range` | `range` (Range) | | Fill a sensor message; reading is a placeholder |
| `minimal` | `battery` (Float32) | `cmd_vel` (Twist) | Typical robot interface |
| `tutorial` | `count` (UInt32) | `led` (Bool) | First connection: counter and LED |
| `service` | calls `trigger` (Trigger) | serves `reset` (Trigger) | Serve a service and call one; needs `R2S_WITH_SERVICES` and a 64-byte frame ([services recipe](../docs/services-and-parameters.md#services)) |
| `static`, `xmacro`, `xmacro_c` | See sketch | See sketch | Static topic declarations; [choosing a route](../docs/declaring-topics.md) |
| `xmacro_custom` | `reading` (custom message) | | A custom type from a library `r2s-gen types` emits |
| `action` | `spin` feedback/result (LookupTransform) | `spin` goals | Serve one action goal at a time; needs `R2S_WITH_ACTIONS` and a 128-byte frame ([actions recipe](../docs/services-and-parameters.md#actions)) |

Compile topic examples with the library's required settings, then upload and
launch the bridge as shown in the README:

```sh
ros2 run r2s_gen r2s-arduino compile \
  --library firmware/ros2serial --fqbn arduino:avr:uno \
  --out firmware/build firmware/ros2serial/examples/hello
```

The action example needs additional feature flags and a smaller frame limit;
it is not built by this topic-only command. See
[Services and parameters](../docs/services-and-parameters.md).

The examples show ROS integration, not sensor wiring or device drivers. Replace
placeholder readings and callbacks with your own drivers, preserving frequent
spin calls. `button` publishes changes only; `button_led` repeats state so late
subscribers see the current value.

For other build systems, `cmake_minimal` demonstrates generated C firmware on
AVR, `pio_hello` uses PlatformIO, and `ch32v_minimal` demonstrates the CH32V port.
`ch32v_pio` builds that port for both parts through the community CH32V
platform; see [CH32V on PlatformIO](../docs/ch32v-platformio.md).
See [Custom interfaces](../docs/custom-interfaces.md) for generation and
[Without hardware](../docs/without-hardware.md) for host simulation.

On AVR both CMake firmwares receive through the RX-complete interrupt into
the core ring (`R2S_WITH_RX_RING`); [the porting guide](../docs/04-porting.md#mapping-the-contract-onto-a-device)
covers which receive path fits a new port.

`r2s_examples` is the custom-type walkthrough: a ROS interface package
with one message, one service and one action, and a firmware that uses all
three through the generated static API. It builds with CMake for the
ATmega328P, and an end-to-end scenario runs it against the bridge. Start there
when your robot needs its own types instead of the bundled ones.
