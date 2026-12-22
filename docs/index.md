# Documentation index

Every page in one place. New here? Start with [the walkthrough](walkthrough.md)
or the [15-minute tutorial](tutorial.md), then find your task below.

## Make it part of your robot

| I want to… | Read |
| --- | --- |
| Add publishing and subscriptions to my sketch | [Firmware guide](firmware.md) |
| Use an ESP32, ESP32-S3 or ESP32-C3 board | [ESP32 boards](esp32.md) |
| Choose how to declare my topics | [Declaring topics](declaring-topics.md) |
| Build in C, with CMake or PlatformIO, or on my own board | [C and bare metal](c-and-bare-metal.md) |
| Start the bridge with my robot; rename topics or connect several boards | [Robot integration](robot-integration.md) |
| Use my own `.msg` files and generate sources with colcon | [Custom interfaces](custom-interfaces.md) |
| Take my own `.msg` to a board from the Arduino IDE | [Custom messages in the Arduino IDE](arduino-ide-custom-messages.md) |
| Emit a library for my own types, without `r2s.yaml` | [The library route](type-library.md) |
| Set or change the storage bound of a message field | [Message bounds](message-bounds.md) |
| See the limits the bundled types ship with | [Message bounds](message-bounds.md#the-built-in-types-limits) |
| Use parameters, services, or understand action support | [Services and parameters](services-and-parameters.md) |
| Find an example for a sensor or actuator | [Examples](../examples/README.md) |
| Port a ROS 1 rosserial sketch | [Migration guide](03-port-rosserial-sketch.md) |
| Run ros2serial on a board of your own | [Porting guide](04-porting.md) |
| Diagnose a board that does not connect | [Troubleshooting](troubleshooting.md) |
| Try the system without a board | [Without hardware](without-hardware.md) |
| Harden a board against hostile input | [Device and graph trust](security.md) |
| See what was validated on real boards | [Real-board validation](hardware-validation.md) |
| See which distros releases support, and how versions work | [Release policy](releasing.md) |

## More pages

| Page | What it covers |
| --- | --- |
| [Testing](01-testing.md) | What is tested where, and how the tests stay honest |
| [CH32V family target](05-ch32v-family.md) | Which CH32V parts are supported, and what each one proves |
| [RP2040 and RP2350 targets](06-rp2040-rp2350.md) | Which Pico routes are supported, and what each one proves |
| [STM32 HAL port](06-stm32-hal.md) | How the STM32 HAL glue is shaped, and which boards come first |
| [Custom messages in the Arduino IDE](arduino-ide-custom-messages.md) | Your own message from its definition to a running board |
| [The library route](type-library.md) | Emit a type library, and know what it cannot carry |
| [Message bounds](message-bounds.md) | Where a field's storage comes from, and how to change it |
| [CH32V on PlatformIO](ch32v-platformio.md) | Build the CH32V example with the community platform |
| [Release sign-off](release-signoff.md) | The signed audit of this release |
| [Tutorial screenshots](tutorial-screenshots.md) | The shots the tutorial page reserves |
| [Mutation and fuzz numbers](robustness.md) | Nightly scores, floors and seed coverage |
| [Framing and CRC benchmark](benchmarks/framing-crc.md) | Why the frame check is bitwise CRC-16/MCRF4XX |
| [Encoding benchmark](benchmarks/encoding-packed-vs-cdr-vs-mavlink.md) | Packed, CDR and MAVLink, measured |
| [Per-job install cost](benchmarks/ci-per-job-install-cost.md) | What each CI job installs, and what it costs |
| [Bridge idle spike](benchmarks/bridge-spike-719.md) | Floor, profile, events executor and USB latency behind idle |
| [Research: generic services](research/R4-generic-service-and-client-apis.md) | Generic service and client APIs per distro |
| [Research: codebase organization](research/R15-codebase-organization.md) | The tree review behind the current layout |
