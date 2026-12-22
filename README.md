<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/artwork/ros2serial-white.png">
  <source media="(prefers-color-scheme: light)" srcset="docs/artwork/ros2serial.png">
  <img src="docs/artwork/ros2serial.png" alt="ros2serial logo" width="192" height="192">
</picture>

# ros2serial

[![CI](https://github.com/apojomovsky/ros2serial/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/apojomovsky/ros2serial/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/apojomovsky/ros2serial?include_prereleases)](https://github.com/apojomovsky/ros2serial/releases)
[![License: MIT](https://img.shields.io/github/license/apojomovsky/ros2serial)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Lyrical%20%7C%20Rolling-22314e?logo=ros)](docs/installation.md)
[![coverage](https://apojomovsky.github.io/ros2serial/coverage/coverage.svg)](https://apojomovsky.github.io/ros2serial/coverage/coverage.html)

</div>

ros2serial connects a microcontroller to ROS 2 over a serial cable. It is rosserial for ROS 2. Declare a publisher and a
subscription in your Arduino sketch, flash it, start one bridge node, and your
board's sensors and actuators are ordinary ROS 2 topics, services and actions.
No RTOS, no network stack, no topic configuration on the host, and it fits
on an 8-bit Arduino Uno with room to spare.

```mermaid
flowchart LR
    hardware["Your sensors and actuators"] <--> sketch["Your Arduino sketch"]
    sketch <-->|"USB serial / UART"| bridge["r2s_bridge"]
    bridge <--> robot["Your ROS 2 nodes"]
```

## What the firmware looks like

```cpp
#include <Arduino.h>
#include <ros2serial.h>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/twist.hpp>

void set_motors(double linear, double angular);  // your motor driver
float read_battery();                            // your sensor reading

r2s::Node node("base_controller");
r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { set_motors(msg.linear.x, msg.angular.z); }
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);

std_msgs::msg::Float32 battery;

void setup() { node.begin(Serial, 115200); }

void loop()
{
    battery.data = read_battery();
    (void)battery_pub.publish(battery);  // a dropped reading is replaced next loop
    node.spin_some();
}
```

That is the complete firmware side. The API is named after `rclcpp`. The host
needs no topic list: the board announces its names and types when it connects,
and `/battery` and `/cmd_vel` appear on the graph.

## Why ros2serial

**Small enough for an Uno.** The two-topic button and LED example is 12,548
bytes of flash and 1,220 bytes of RAM on an Uno, with a worst-case stack of
182 bytes. That stack figure is proven, not sampled: the core never recurses
and never calls through a pointer, so a static call-graph analysis finds the
true maximum. With 512 bytes of RAM kept free for your own code, an Uno holds
up to 96 `Float32` publishers and a Mega up to 240. CI rebuilds the examples
and fails a pull request that grows flash, RAM or stack past its budget.

**Light on the host.** The bridge idles at about 0.3% of one CPU core and
stays under 1% with the board publishing at 10 Hz. That is about two tenths of
a point above an empty `rclcpp` node, on Fast DDS, Cyclone DDS and Zenoh
alike. It sleeps until the serial port has data or a deadline is due, about
six wakeups a second when idle. Over a virtual serial link, a command
published on the host reaches the firmware and its echo returns in 2.6 ms at
the median.

**Lean on the wire.** The packed encoding is smaller than CDR for every bundled
type: a `Twist` takes 24 bytes against CDR's 52, a `Bool` 1 byte against 5. On
an Uno, encoding a message costs under a third of the time its bytes spend on
the wire at 115200 baud.

**More than topics.** Parameters, services and actions run on a separate
reliable channel, and the bridge presents an action on the board as a standard
ROS 2 action server. Logs reach `/rosout`, link health reaches `/diagnostics`,
and the board can stamp messages in host time. 30 common message types, 3 service
types and 1 action ship ready to use. Your own `.msg`, `.srv` and `.action`
files generate the code, from colcon or from the command line.

**Tested hard.** Line coverage is between 98.6% and 99.8% in each of the
core, the C++ layer, the generator and the bridge. Every normative rule in
the protocol specification names the tests that cover it, and CI checks the
mapping. In CI the Uno and Mega firmware runs end to end in the simavr
simulator, and the bridge runs end to end on Jazzy, Lyrical and Rolling, each
under Fast DDS, Cyclone DDS and Zenoh. Host builds run under ASan and UBSan,
and every byte parser is fuzzed. Nightly runs add mutation testing, a
two-hour soak and a big-endian run under QEMU.

## Supported boards

| Board | MCU | Build with | Status |
| --- | --- | --- | --- |
| Arduino Uno | ATmega328P | Arduino IDE, Arduino CLI | Supported. Runs end to end in the simulator in CI; not yet run on a physical Uno |
| Arduino Mega 2560 | ATmega2560 | Arduino IDE, Arduino CLI | Supported. Tested on a real board |
| ESP32-S3 (UART or USB CDC) | Xtensa | Arduino IDE, Arduino CLI | Supported. Tested on a real board over both |
| ESP32, ESP32-C3 (UART or USB CDC) | Xtensa, RISC-V | Arduino IDE, Arduino CLI | Compiles; not yet tried on a board. Expected to work like the S3 |
| CH32V003, CH32V002 | RISC-V | C, `r2s-gen` | Compiles; not yet tried on a board. Early: expect to debug |
| STM32F103 (Blue Pill) | Cortex-M3 | C, `r2s-gen` | Compiles; not yet tried on a board. Early: expect to debug |
| RP2040 (Pico) | Cortex-M0+ | C, `r2s-gen` | Compiles; not yet tried on a board. Early: expect to debug |
| PIC18F4550 | PIC18 | C, `r2s-gen` | In development, not usable yet |

What the status column means:

- **Tested on a real board:** the firmware was flashed to a physical board and run end to end with ROS 2.
- **Supported, simulator only:** the same firmware runs end to end in a simulator in CI. It should work on the board; nobody has confirmed it on a physical one yet.
- **Compiles; not yet tried on a board:** CI builds the firmware for this chip, but it has never run on a physical board. You can try it, and a report of what happens is welcome, but treat it as early.

[Real-board validation](docs/hardware-validation.md) records each board run. Other Arduino-compatible boards (Leonardo, Micro, Nano Every, SAMD, Teensy, ESP8266) are not supported yet.

The firmware core is portable C99 with no `malloc` and no hardware access, so
a new board needs four small C functions and an init: see the [porting
guide](docs/04-porting.md). Beyond the Arduino IDE and CLI, firmware builds
with [PlatformIO, CMake or your own toolchain](docs/c-and-bare-metal.md).

## Get started

There are two ways in. Pick one; they lead to the same result, a board
publishing and subscribing on your ROS 2 graph.

### Path A: Arduino IDE, step by step

For a first board and a first ROS 2 serial project. The
[15-minute tutorial](docs/tutorial.md) goes from the Arduino IDE to a board
talking with ROS 2, with screenshots from a real Mega 2560.

### Path B: command line

For people comfortable with a terminal, ROS 2 and Arduino CLI. This example,
on an Uno with ROS 2 Jazzy on Linux, publishes a button on pin 2 as `/button`
and drives `LED_BUILTIN` from `/led`.

**1. Build the host packages** (needs ROS 2, colcon and rosdep; see
[installation](docs/installation.md)):

```sh
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/apojomovsky/ros2serial.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to r2s_bridge r2s_gen --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

**2. Compile and flash the example** (needs Arduino CLI with the AVR core; for
a Mega use `arduino:avr:mega`):

```sh
ros2 run r2s_gen r2s-arduino library --out firmware/ros2serial
ros2 run r2s_gen r2s-arduino compile \
  --library firmware/ros2serial --fqbn arduino:avr:uno \
  --out firmware/build firmware/ros2serial/examples/button_led
arduino-cli upload --port /dev/ttyACM0 --fqbn arduino:avr:uno \
  --input-dir firmware/build firmware/ros2serial/examples/button_led
```

**3. Start the bridge** on the port `arduino-cli board list` reports:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/ttyACM0
```

**4. Talk to the board** from a second sourced terminal:

```sh
ros2 topic echo /button std_msgs/msg/Bool
ros2 topic pub --once /led std_msgs/msg/Bool '{data: true}'
```

Each step explained, plus a one-command board check, is in
[the walkthrough](docs/walkthrough.md). No board at hand? Run the same
firmware on an emulated Uno: [without hardware](docs/without-hardware.md).

## Release status

ros2serial is pre-1.0 and moving fast. Each [GitHub
release](https://github.com/apojomovsky/ros2serial/releases) carries the
Arduino library as a ZIP for the IDE, the generator as a Python sdist and
wheel, and an SBOM, with `SHA256SUMS` and a provenance attestation for each file
([verifying a download](docs/installation.md#verifying-a-release-download)).
ROS 2 binary packages are not in the ROS apt repository yet; that release is
pending, so the host side builds from source as shown above. Jazzy
and Lyrical are supported, Rolling on a best-effort basis. The wire is
protocol v5 and may change before 1.0, so use firmware and host packages from
the same release. See the [release policy](docs/releasing.md).

## Documentation

| I want to | Read |
| --- | --- |
| Add topics to my sketch | [Firmware guide](docs/firmware.md) |
| Use an ESP32 board | [ESP32 boards](docs/esp32.md) |
| Fit more topics in less RAM | [Declaring topics](docs/declaring-topics.md) |
| Add parameters, services or actions | [Services and parameters](docs/services-and-parameters.md) |
| Use my own message types | [Custom interfaces](docs/custom-interfaces.md) |
| Launch the bridge with my robot, or connect several boards | [Robot integration](docs/robot-integration.md) |
| Port a ROS 1 rosserial sketch | [Migration guide](docs/03-port-rosserial-sketch.md) |
| Find an example for a sensor or actuator | [Examples](examples/README.md) |
| Fix a board that does not connect | [Troubleshooting](docs/troubleshooting.md) |
| Harden a robot that carries a board | [Device and graph trust](docs/security.md) |
| See every measured number | [Budgets](docs/budgets.md), [capacity](docs/capacity.md), [bridge CPU](docs/benchmarks/bridge-idle-cpu.md) |
| Browse every page | [Documentation index](docs/index.md) |

## How it compares

Coming from **rosserial**, you keep the same sketch-to-ROS workflow, in ROS 2,
with a [migration guide](docs/03-port-rosserial-sketch.md) that ports an
existing sketch. **micro-ROS** provides a broader ROS client environment on
supported embedded platforms through a DDS-XRCE agent. ros2serial stays a
small firmware library and a serial bridge, down to 8-bit boards; for WiFi
boards, micro-ROS or zenoh-pico fit better.

## Contributing and license

Contributors use the pinned Docker image and the `make` entry points in
[Contributing](CONTRIBUTING.md). The [architecture](docs/02-architecture.md)
and [design](docs/00-design.md) explain the internals, and the [protocol
specification](spec/protocol.md) defines the wire format.

MIT licensed; see [LICENSE](LICENSE). Bundled message definitions keep their
upstream licenses: Apache 2.0 for `common_interfaces` and `rcl_interfaces`,
BSD 3-Clause for the `tf2_msgs` types. To report a vulnerability privately,
see the [security policy](SECURITY.md).
