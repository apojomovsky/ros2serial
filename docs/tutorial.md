# First connection in 15 minutes

Your Arduino counts on a ROS topic, and a short host node answers back by
lighting its LED. You install the library, flash one tiny sketch, start the
bridge, and talk to the board from ROS 2. About 15 minutes, one path, no
wiring: the sketch uses the board's built-in LED.

You need an Arduino Mega 2560 with its USB cable, the Arduino IDE 2.x, and
Linux with ROS 2 Jazzy and a workspace set up as
[installation](installation.md) describes. An Uno works the same way: where
the page names the Mega entry, pick the Uno entry instead. When the board
misbehaves, start at [troubleshooting](troubleshooting.md).

The screenshots below come from a real run on a Mega 2560, captured with
Arduino IDE 2.3.11. The [shot
list](tutorial-screenshots.md) names every state for a re-capture.

## 1. Install the library

Build the library zip from a checkout of the repository. Releases from v0.6.0
on also carry the zip, so you can download
`ros2serial-arduino-<version>.zip` from the release instead and skip to the
install step.

```sh
git clone https://github.com/apojomovsky/ros2serial.git
cd ros2serial
bash scripts/build-release-artifacts.sh --out dist
```

The zip lands at `dist/ros2serial-arduino-<version>.zip`. Install it
through *Sketch > Include Library > Add .ZIP Library* and pick the file.
Install from the zip instead of the Library Manager: the zip already holds
the core, the message headers, and the examples.

![Sketch menu with Include Library open on Add .ZIP Library](images/tutorial/01-zip-menu.png)

*Adding the library zip through Sketch > Include Library.*

The output panel confirms the install, and the library appears under
*Contributed libraries* in the same menu.

![IDE listing ros2serial under Contributed libraries, output panel confirming the install](images/tutorial/02-library-listed.png)

*The IDE lists ros2serial under Contributed libraries after the install.*

## 2. Open the sketch

Choose *File > Examples > ros2serial > tutorial*. The sketch publishes a
counter and listens for the LED command:

![The tutorial sketch open in the IDE](images/tutorial/03-sketch-open.png)

*The tutorial example, opened from File > Examples.*

<!-- tutorial-file: examples/arduino_tutorial/arduino_tutorial.ino -->
```text
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Tutorial sketch: publish a counter, drive the LED from the host.
// Try it with: ros2 topic echo /count std_msgs/msg/UInt32 --once
// (bridge launch as in docs/tutorial.md).
#include <ros2serial.h>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>

r2s::Node node("tutorial");
r2s::Publisher<std_msgs::msg::UInt32> count_pub(node, "count");

void on_led(const std_msgs::msg::Bool &msg) { digitalWrite(LED_BUILTIN, msg.data ? HIGH : LOW); }
r2s::Subscription<std_msgs::msg::Bool> led_sub(node, "led", on_led);

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);
    node.begin(Serial, 115200);
}

void loop()
{
    static uint32_t count;
    static unsigned long last;
    // A refused registration left the node unconnected, so there is nothing to send.
    if (node.registration_error()) {
        return;
    }
    node.spin_some();
    // Twice a second is plenty for a counter; a publish every loop
    // would flood the link and hit TX_BUSY instead. Off the link there
    // is nothing to send, so the handshake above runs alone.
    if (!node.connected() || millis() - last < 500u) {
        return;
    }
    last = millis();
    std_msgs::msg::UInt32 msg = std_msgs::msg::UInt32::zeroed();
    msg.data = count;
    if (count_pub.publish(msg) == R2S_OK) {
        count++;
    }
}
```

The node is called `tutorial`. It publishes the counter on `count` twice a
second and drives the built-in LED from whatever arrives on `led`.

## 3. Select the board and port, then upload

Open the board picker at the top of the window, the *Select Board* box,
and choose the entry naming your board with its port. The shots show the
Mega 2560 on `/dev/ttyACM2`; the node number changes when the board is
replugged, so your machine may report another one. On an Uno the same box
names the Uno entry.

![Board picker with Arduino Mega 2560 selected](images/tutorial/04-board-menu.png)

*The board picker with the Mega 2560 entry selected.*

Under *Tools > Port* the same port stays checked beside the board's name.

![Port menu with the Mega 2560 port selected](images/tutorial/05-port-menu.png)

*The port menu with the Mega 2560 port selected.*

Press Upload. The output panel ends with `Done uploading.`

![IDE with the Mega 2560 still selected](images/tutorial/06-upload-done.png)

*The Mega 2560 stays selected in the status bar.*

## 4. Build the bridge workspace

The bridge is a regular ROS 2 node, so it lives in a workspace. With your
ROS 2 environment sourced, fetch the sources and build the bridge and the
generator:

```sh
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/apojomovsky/ros2serial.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to r2s_bridge r2s_gen --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

Use the release that matches the library you installed: both sides speak
the protocol in [the protocol reference](../spec/protocol.md), so firmware
and host packages come from the same checkout.

## 5. Start the bridge and see the counter

Launch the bridge on the board's port in a terminal with the workspace
sourced. Keep this terminal running. Substitute the port your board
appeared on for `/dev/ttyACM0` below.

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/ttyACM0
```

Opening the port resets the board, so allow the bootloader and the
handshake to finish. The bridge stays silent for `boot_wait_ms` (2.5 s)
after opening: HELLOs arriving in that window are recorded, and the topic
walk starts only at its expiry, so a stale HELLO from before the reset
never starts a walk the bootloader cannot answer. In a second sourced
terminal, list the topics:

```sh
ros2 topic list
```

```text
/count
/diagnostics
/led
/parameter_events
/rosout
```

The board's pair is `/count` and `/led`; the rest belongs to the node
itself.

![Terminal showing ros2 topic list with /count and /led among the topics](images/tutorial/07-topic-list.png)

*The board's pair among the bridge's own topics.*

Read one counter value:

```sh
ros2 topic echo /count std_msgs/msg/UInt32 --once
```

```text
data: 16
---
```

Any number proves the path: the sketch, the serial link, and the bridge
agree.

## 6. Answer from a host node

A short node subscribes to the counter and publishes the LED state back, so
the board reacts. It ships beside the sketch and needs nothing beyond the
ROS 2 install. The board speaks best effort, so the node asks for the same
policy on both ends: with the default policy ROS would warn about
incompatible QoS and deliver nothing.

<!-- tutorial-file: examples/arduino_tutorial/host_talk.py -->
```text
#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Answer the tutorial board: light its LED on even counts."""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import UInt32

BEST_EFFORT = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class Talk(Node):
    """Subscribe to the board counter, publish the LED state."""

    def __init__(self):
        """Create the LED publisher and the counter subscription."""
        super().__init__('tutorial_host')
        self.pub = self.create_publisher(Bool, 'led', BEST_EFFORT)
        self.create_subscription(UInt32, 'count', self.on_count, BEST_EFFORT)

    def on_count(self, msg):
        """Light the LED while the counter is even."""
        self.pub.publish(Bool(data=msg.data % 2 == 0))


def main():
    """Spin until the reader stops the node."""
    rclpy.init()
    node = Talk()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

Run it from the workspace checkout in a sourced terminal:

```sh
python3 ~/ros2_ws/src/ros2serial/examples/arduino_tutorial/host_talk.py
```

Read back what it publishes in another terminal:

```sh
ros2 topic echo /led std_msgs/msg/Bool --once
```

```text
data: false
---
```

The board's built-in LED follows the counter now: on for even counts, off
for odd ones.

![Terminal showing ros2 topic echo /led printing a reading](images/tutorial/08-host-node-led.png)

*The host node's reading on /led.*

## 7. Optional: one service call

The `service` example serves a `reset` service through the reliable
channel. It needs feature flags, so the shipped library leaves it out:
open `examples/arduino_service` from the repository checkout instead,
enable the channel in the installed library's `src/r2s_config.h` by
uncommenting `R2S_WITH_SERVICES` and setting `R2S_MAX_FRAME` to `64`,
and upload the sketch. With the bridge still running, call it once:

```sh
ros2 service call /reset std_srvs/srv/Trigger {}
```

```text
waiting for service to become available...
requester: making request: std_srvs.srv.Trigger_Request()

response:
std_srvs.srv.Trigger_Response(success=True, message='ok')
```

[Parameters, services, and
actions](services-and-parameters.md#enabling-a-channel) says what each
channel needs.

## Where next

Add publishing and subscriptions to your own sketch in the [firmware
guide](firmware.md), or try the same path without a board in [without
hardware](without-hardware.md).

## About the screenshots

The eight illustrations above are captures of the real run, taken by
`make capture-tutorial-shots` with Arduino IDE 2.3.11 on a Mega 2560.
The raw frames live under `docs/images/tutorial/raw/`, the annotated page
images beside them, and `docs/images/tutorial/annotations.txt` says which
callout each image draws. Re-running the capture and
`scripts/annotate-tutorial-shots.sh` redraws every image from the new
frames.
