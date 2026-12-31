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

**Your microcontroller's sensors and actuators as ordinary ROS 2 topics, over
a serial cable.** ros2serial brings rosserial's workflow to
ROS 2: declare publishers and subscriptions in the sketch, flash it, start one
bridge node. The board needs no RTOS and no network stack, the host needs no
topic list, and it all fits on an 8-bit Arduino Uno.

It is for people who put microcontrollers in robots: motor bases, sensor
boards, button panels, or a rosserial sketch that has to move to ROS 2.

[Get started](#get-started) ·
[Try it without a board](docs/without-hardware.md) ·
[Supported boards](#supported-boards) ·
[Is it the right tool?](#is-it-the-right-tool) ·
[Documentation](#documentation)

## A complete sketch

This is all of it, apart from your two driver functions:

```cpp
#include <Arduino.h>
#include <ros2serial.h>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>

void set_motors(double linear, double angular);  // your motor driver
bool read_battery(float &volts);                 // your sensor: true when a new reading is ready

r2s::Node node("base_controller");
r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { set_motors(msg.linear.x, msg.angular.z); }
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);

std_msgs::msg::Float32 battery;

void setup() { node.begin(Serial, 115200); }

void loop()
{
    node.spin_some();
    if (node.connected() && read_battery(battery.data)) {
        (void)battery_pub.publish(battery);  // the result says why, if it was not sent
    }
}
```

Start the bridge on the board's port:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/ttyACM0
```

The board announces its topics and types when it connects, and they are on the
graph:

```console
$ ros2 topic list -t
/battery [std_msgs/msg/Float32]
/cmd_vel [geometry_msgs/msg/Twist]
/diagnostics [diagnostic_msgs/msg/DiagnosticArray]
/parameter_events [rcl_interfaces/msg/ParameterEvent]
/rosout [rcl_interfaces/msg/Log]
```

From here your nodes, `ros2 topic` and rosbag2 use `/battery` and `/cmd_vel` as
they would any topic, with one thing to know: board topics are best effort by
default, and a default `rclcpp` subscription asks for reliable, so it receives
nothing. Subscribe with `rclcpp::SensorDataQoS()`, or set the bridge's
[`qos.overrides`](docs/robot-integration.md#observe-the-link).

On an Uno, a sketch with this interface takes about 12 KB of the 32 KB of flash
and 1.3 KB of the 2 KB of RAM.

## What you get

- **An API modelled on `rclcpp`.** `r2s::Node`, `r2s::Publisher<T>` and
  `r2s::Subscription<T>` read like a ROS 2 node, with the standard message
  names. If you would rather write C, or build with
  [CMake, PlatformIO or your own toolchain](docs/c-and-bare-metal.md), the same
  core has a C API.
- **More than topics.** Services in both directions, actions and parameters run
  on a separate acknowledged channel, and an action on the board appears as a
  standard ROS 2 action server. The board can also log to `/rosout` and stamp
  messages in ROS time. All of these are compiled out until you
  [enable them](docs/services-and-parameters.md#enabling-a-channel); logging has
  its own flag, [`R2S_WITH_LOG`](docs/firmware.md#message-storage-and-limits).
- **Common messages included, yours generated.** 30 message types, 3 service
  types and 1 action ship ready to use. Your own `.msg`, `.srv` and `.action`
  files [generate the code](docs/custom-interfaces.md), from colcon or from the
  command line.
- **A regular ROS 2 node on the host.** [Remap, namespace and
  launch](docs/robot-integration.md) it like any other, with one instance per
  board. CI runs it end to end on Jazzy, Lyrical and Rolling, each under
  Fast DDS, Cyclone DDS and Zenoh.
- **A core you can review.** Portable C99 with no `malloc`, no recursion, no
  function pointers and no hardware access. A [new
  board](docs/04-porting.md) needs four small C functions and an init.
- **A written protocol.** The [specification](spec/protocol.md) is versioned and
  comes with test vectors that the C core, the bridge and a Python reference
  codec all have to pass.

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
- **Runs end to end in the simulator:** CI runs the same firmware against the real bridge on an emulated chip. It should work on the board; nobody has confirmed it on a physical one yet.
- **Compiles; not yet tried on a board:** CI builds the firmware for this chip, but it has never run on a physical board. Treat it as early.

[Real-board validation](docs/hardware-validation.md) records each board run. If
you have an Uno, an ESP32 or an ESP32-C3, `make hardware-check` flashes an
example, exercises it and prints a short report, and [sending that
report](docs/hardware-validation.md#reporting-one) is a very useful
contribution. The CH32V, STM32 and RP2040 ports have no such command yet, but if
you flash one, a report of what happened is just as welcome. Other Arduino-compatible boards (Leonardo, Micro, Nano Every,
SAMD, Teensy, ESP8266) are not supported yet.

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
a Mega use `arduino:avr:mega`). Replace `/dev/ttyACM0` with the port that
`arduino-cli board list` reports for your board:

```sh
ros2 run r2s_gen r2s-arduino library --out firmware/ros2serial
ros2 run r2s_gen r2s-arduino compile \
  --library firmware/ros2serial --fqbn arduino:avr:uno \
  --out firmware/build firmware/ros2serial/examples/button_led
arduino-cli upload --port /dev/ttyACM0 --fqbn arduino:avr:uno \
  --input-dir firmware/build firmware/ros2serial/examples/button_led
```

**3. Start the bridge** on the same port:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/ttyACM0
```

**4. Talk to the board** from a second sourced terminal:

```sh
ros2 topic echo /button std_msgs/msg/Bool
ros2 topic pub --once /led std_msgs/msg/Bool '{data: true}'
```

Each step explained, plus a one-command board check, is in
[the walkthrough](docs/walkthrough.md).

### No board at hand?

The same firmware runs on an emulated Uno, or as a process on your computer,
against the real bridge: see [without hardware](docs/without-hardware.md). It
needs Docker and the contributor image, which carries every tool.

## When things go wrong

Serial links lose bytes, boards reset and firmware goes stale. This is what
ros2serial does about it:

| What happens | What ros2serial does |
| --- | --- |
| Noise corrupts a frame | A CRC-16 on every frame catches it. The frame is dropped and counted, and the receiver picks up again at the next delimiter |
| A topic message from the board is lost | The bridge counts the sequence gap per topic and shows it in `/diagnostics`. Topics are best effort, so it is not sent again |
| The board resets or the cable is pulled | Heartbeats notice within about two seconds. The bridge reconnects and repeats the handshake by itself, and keeps its publishers and subscriptions if the topics are unchanged |
| Firmware and host disagree on a message definition | The type hashes differ, so the bridge refuses that topic with a logged reason instead of decoding it wrongly |
| A string or array is longer than its storage | On the board, `publish()` returns an error and sends nothing. Data is never truncated silently |
| A service call or parameter update is lost | It is retransmitted, and applied at most once. If the retries run out, the failure is counted |
| Another program has locked the port | The bridge says so in its log and connects once the port is free. A program that opened the port without a lock [cannot be detected](docs/troubleshooting.md#upload-or-launch-cannot-open-the-port) |

The serial line itself is not authenticated. [Device and graph
trust](docs/security.md) lists the limits the bridge enforces and what it leaves
to SROS2.

## How it works

```mermaid
flowchart LR
    subgraph board["Microcontroller"]
        sketch["Your sketch"] <--> core["ros2serial library<br/>packs and frames messages"]
    end
    subgraph host["Linux host"]
        bridge["r2s_bridge<br/>converts to and from ROS 2 messages"] <--> nodes["Your ROS 2 nodes"]
    end
    core <-->|"USB serial or UART"| bridge
```

The firmware sends each message as its packed fields, with a topic number, a
sequence number and a CRC, in a frame that ends in a zero byte. The bridge looks
up the message type installed on the host, converts the payload and publishes
it. Your board never handles DDS or CDR, and the bridge needs no rebuild when
you add a topic. The [architecture page](docs/02-architecture.md) maps this to
the source tree.

## Measured cost

**On the board.** If the 1.3 KB of RAM above is too much, declaring the same two
topics in an [X-macro list](docs/declaring-topics.md) brings it to 0.9 KB, and
the flash to about 11 KB, without changing the sketch body. In exchange, a list
cannot declare services or per-topic QoS, and that example uses slightly more
stack. With 512 bytes of RAM kept free for your code, an Uno holds up to 32
`Float32` publishers declared as objects, or 96 declared in a list. Most
examples carry a flash, RAM and stack budget, and CI fails a pull request that
takes one past it.

**On the wire.** The packed encoding is smaller than CDR for every bundled type:
from an Uno, a `Twist` takes 24 bytes against CDR's 52, and a `Bool` 1 byte
against 5. Encoding a message costs an Uno under a third of the time its bytes
spend on the wire at 115200 baud.

**On the host.** The bridge idles at about 0.3% of one CPU core and stays under
1% with the board publishing at 10 Hz. That idle figure is about [two tenths of a
point above an empty `rclcpp` node](docs/benchmarks/bridge-spike-719.md), on
Fast DDS, Cyclone DDS and Zenoh alike. Over a virtual serial link, a command
published on the host reaches the firmware and its echo returns in 2.6 ms at the
median. A real USB adapter adds its own latency.

Methods and full tables: [size and stack budgets](docs/budgets.md),
[capacity per board](docs/capacity.md),
[encoding](docs/benchmarks/encoding-packed-vs-cdr-vs-mavlink.md),
[bridge CPU and latency](docs/benchmarks/bridge-idle-cpu.md).

## Is it the right tool?

ros2serial is a small firmware library and a serial bridge, and it intends to
stay that way. It fits when the board is wired to a Linux computer running
ROS 2, down to 8-bit boards with 2 KB of RAM.

| Your situation | A better fit |
| --- | --- |
| The board connects over WiFi | [micro-ROS](https://micro.ros.org) or [zenoh-pico](https://github.com/eclipse-zenoh/zenoh-pico). ros2serial is serial only |
| A 32-bit board with an RTOS, where you want a fuller ROS 2 client environment on the device | micro-ROS, which provides one through its DDS-XRCE agent |
| The robot still runs ROS 1 | rosserial, whose workflow this project follows |
| You stream images or other bulk data | A faster link. At 115200 baud, one `Imu` message from an Uno takes about 15 ms |
| You need full DDS QoS on the board | A client that runs closer to DDS; check what each one supports. Here it is a non-goal: topics stay best effort on the wire |
| You need a frozen wire format today | Waiting for 1.0. The protocol may change until then |

Moving from rosserial? The [migration guide](docs/03-port-rosserial-sketch.md)
lists the renames, the rules that are more than a rename, and a sketch before
and after.

## How it is tested

- **End to end, on every pull request that can affect it.** Uno and Mega
  firmware runs in the simavr simulator against the real bridge. The compile,
  launch, echo and publish commands of the quickstart above run there too.
- **Against the specification.** Each rule in the protocol names the tests that
  cover it, and CI checks the mapping. The one exception is a rule for the
  compact handshake, which is not implemented yet.
- **Against hostile input.** The frame decoder, the message codec, the session
  logic and the bridge's converter and router are fuzzed. The core and the
  bridge run under ASan and UBSan, and the bridge also under ThreadSanitizer.
- **Every night.** Two-hour soak runs, a big-endian run under QEMU, longer
  fuzzing, and mutation testing with a minimum score per component: 85% for the
  core, 80% for the generator, 75% for the C++ layer and 70% for the bridge.
- **For coverage.** Line coverage is above 98% in each of those four
  components, and the [report](https://apojomovsky.github.io/ros2serial/coverage/coverage.html)
  is public.

[Testing](docs/01-testing.md) and [mutation and fuzz
numbers](docs/robustness.md) have the details, and the [quality
declaration](QUALITY_DECLARATION.md) states what the project does and does not
claim under REP-2004.

## Project status

ros2serial is pre-1.0 and moving fast.

- **Ready to use:** topics on the boards marked Supported, and services and
  actions on the Uno and Mega, where CI runs them end to end in the simulator.
  Jazzy and Lyrical are supported, and Rolling is best effort.
- **Less proven:** parameters, which run end to end on the virtual MCU but not
  yet on an emulated board with the bridge, and services, actions and parameters
  on the ESP32-S3, where CI builds only topic sketches.
- **Early:** the CH32V, STM32 and RP2040 ports.
- **May change before 1.0:** the APIs and the wire, currently protocol v5. Use
  firmware and host packages from the same release; the bridge refuses a
  protocol version it does not support.
- **Not available yet:** ROS 2 binary packages. That release is
  [pending](https://github.com/apojomovsky/ros2serial/issues/161), so the host
  side builds from source as shown above.

Each [GitHub release](https://github.com/apojomovsky/ros2serial/releases)
carries the Arduino library as a ZIP for the IDE, the generator as a Python
sdist and wheel, and an SBOM, with `SHA256SUMS` and a provenance attestation for
each file ([verifying a download](docs/installation.md#verifying-a-release-download)).
See the [changelog](CHANGELOG.md) and the [release policy](docs/releasing.md).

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
| Browse every page | [Documentation index](docs/index.md) |

## Contributing

Bug reports, board reports and pull requests are welcome.
[Contributing](CONTRIBUTING.md) goes from a fresh clone to a merged change: the
toolchain lives in a pinned Docker image, and `make` runs the same checks CI
does. The [design](docs/00-design.md) explains why things are the way they are.

To report a vulnerability privately, see the [security policy](SECURITY.md).

## License

MIT licensed; see [LICENSE](LICENSE). Bundled message definitions keep their
upstream licenses: Apache 2.0 for `common_interfaces` and `rcl_interfaces`,
BSD 3-Clause for the `tf2_msgs` types.
