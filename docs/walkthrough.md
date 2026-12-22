# Connect your first board

A complete pass from a fresh checkout to a board talking on the ROS 2 graph.
For the guided IDE path with screenshots, start with the [15-minute
tutorial](tutorial.md) instead; the steps below are the command-line reference,
kept word for word with what the checks run.

This walkthrough uses an Arduino Uno, ROS 2 Jazzy on Linux, and Arduino CLI.
It assumes you can read your inputs and drive your outputs already. The example
publishes an active-low button on pin 2 as `/button` and subscribes to `/led`
to control `LED_BUILTIN`. These are independent topics: ROS decides what to do
with a button press.

## 1. Build in your ROS workspace

Start with ROS 2, colcon and rosdep installed and rosdep initialized.
See [Installation](installation.md) for prerequisites and updates.

```sh
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/apojomovsky/ros2serial.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to r2s_bridge r2s_gen --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 run r2s_gen r2s-gen version
```

The host build does not compile or flash your Arduino. The next step prepares
the firmware using tools installed by the workspace.

## 2. Compile and upload

Install Arduino CLI and its AVR core as described in
[Installation](installation.md#arduino-cli). From `~/ros2_ws`:

```sh
ros2 run r2s_gen r2s-arduino library --out firmware/ros2serial
ros2 run r2s_gen r2s-arduino compile \
  --library firmware/ros2serial --fqbn arduino:avr:uno \
  --out firmware/build firmware/ros2serial/examples/button_led
arduino-cli board list
```

Use the port reported for your board in both the upload and launch commands.
Here it is `/dev/ttyACM0`:

```sh
arduino-cli upload --port /dev/ttyACM0 --fqbn arduino:avr:uno \
  --input-dir firmware/build firmware/ros2serial/examples/button_led
```

The library command includes the core, Arduino port, message headers, and
examples. The compile command supplies the bundle's codec flag and its frame, nesting
and topic limits to both the sketch and the library; it enables no optional
channel. For a Mega, replace the FQBN in both commands
with `arduino:avr:mega`.

### Or use the Arduino IDE

If you prefer the IDE, download `ros2serial-arduino-<version>.zip` from the
[releases page](https://github.com/apojomovsky/ros2serial/releases), then choose
*Sketch > Include Library > Add .ZIP Library* and pick the file. That archive
carries the core, the port glue, the message headers and the sketches, so its
examples appear under *File > Examples > ros2serial* and compile as they are.
The archive carries its own `src/r2s_config.h`, so the IDE needs no build
property and nothing else configured. The [firmware
guide](firmware.md#the-frame-limit-is-a-build-input) says where each
route gets its limits. Services, parameters and actions stay off until
enabled: open the installed library's `src/r2s_config.h`, uncomment the
channel's line, and use the frame value beside it. Installing a newer library
replaces that file, so keep the edit to apply it again. [Parameters,
services, and actions](services-and-parameters.md#enabling-a-channel)
details each channel.

A library for your own interface types installs the same way: `r2s-gen types`
writes the archive with `--zip`. [Custom messages in the Arduino
IDE](arduino-ide-custom-messages.md) walks that path end to end, from your
own `.msg` to a board publishing it.

## 3. Start the bridge

In a terminal with the workspace sourced:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/ttyACM0
```

Opening an Uno's port resets it. Allow the bootloader and handshake to finish.
Keep this terminal running and close any Arduino serial monitor using the port.

## 4. Use the topics

In another terminal:

```sh
source ~/ros2_ws/install/setup.bash
ros2 topic echo /button std_msgs/msg/Bool
```

The sketch repeats the debounced state at 10 Hz: `data: true` means pressed,
`data: false` means released. Stop the echo with Ctrl-C, then turn the LED on:

```sh
ros2 topic pub --once /led std_msgs/msg/Bool '{data: true}'
```

Send `{data: false}` to turn it off. Your ROS nodes can now use these topics
like other publishers and subscriptions. The host needs no topic configuration:
the firmware announces its names and types when it connects.

## 5. Check the board with one command

From the repository root, with the board plugged in, the dev image built
(`make image`) and the port from `arduino-cli board list`:

```sh
make hardware-check PORT=/dev/ttyACM0 BOARD=uno
```

It flashes the `button_led` example, starts the bridge, samples `/button`
for half a minute, reads the link counters, drives `/led` and asks you
whether the LED lit. Nothing ROS or Arduino related is installed on your
host: the command runs in the contributor image and passes the device in
with its own group, so your user need not be in `dialout`. It ends with one
block to paste into a report:

```text
== ros2serial hardware check
board: uno
port: /dev/ttyACM0
firmware: arduino_button_led arduino:avr:uno
core: arduino:avr@1.8.6
flash: 12548 bytes
ram: 1220 bytes
handshake: 4.3 s
button rate: 10.0 Hz from 297 messages
longest gap: 120 ms
crc errors: 0
rx overflows: 0
dropped frames: 0
sequence gaps: 0
dropped topic frames: 0
led: lit
verdict: PASS
```

`verdict: FAIL` prints a `failed:` line per reason: a rate outside 8 to
12 Hz, a silence longer than 300 ms, a nonzero counter, or an LED you did not
see light. The format and both verdicts are documented in
[Without hardware](without-hardware.md#checking-a-real-board).
