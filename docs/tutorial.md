# First connection in 15 minutes

Your Arduino counts on a ROS topic, and a short host node answers back by
lighting its LED. You install the library, flash one tiny sketch, start the
bridge, and talk to the board from ROS 2. About 15 minutes, one path, no
wiring: the sketch uses the board's built-in LED.

You need an Arduino Uno with its USB cable, the Arduino IDE 2.x, and Linux
with ROS 2 Jazzy and a workspace set up as [installation](installation.md)
describes. Lyrical works the same way. When the board misbehaves, start at
[troubleshooting](troubleshooting.md).

## 1. Install the library

Open the Library Manager in the IDE (the books icon on the left), search for
`ros2serial`, and install the latest version.

![Library Manager search for ros2serial](artwork/tutorial-01-library-search.png)

![Installed ros2serial library with its version](artwork/tutorial-02-library-installed.png)

## 2. Open the sketch

Choose *File > Examples > ros2serial > tutorial*. The sketch publishes a
counter and listens for the LED command:

![The tutorial sketch open in the IDE](artwork/tutorial-03-sketch-open.png)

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
    if (millis() - last >= 500u) {
        last = millis();
        std_msgs::msg::UInt32 msg = std_msgs::msg::UInt32::zeroed();
        msg.data = count++;
        count_pub.publish(msg);
    }
    node.spin_some();
}
```

The node is called `tutorial`. It publishes the counter on `count` twice a
second and drives the built-in LED from whatever arrives on `led`.

## 3. Select the board and port, then upload

Under *Tools > Board* select *Arduino AVR Boards > Arduino Uno*, and under
*Tools > Port* select the port the Uno appears on (often `/dev/ttyACM0` on
Linux). Press Upload.

![Board menu with Arduino Uno selected](artwork/tutorial-04-board-select.png)

![Port menu with the Uno port selected](artwork/tutorial-05-port-select.png)

The output panel ends with `Done uploading.`

![IDE output panel showing Done uploading](artwork/tutorial-06-upload-done.png)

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

Launch the bridge on the Uno's port in a terminal with the workspace
sourced. Keep this terminal running.

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/ttyACM0
```

Opening the port resets the Uno, so allow the bootloader and the handshake
to finish. In a second sourced terminal, list the topics:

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

![Terminal listing the bridge topics](artwork/tutorial-07-topic-list.png)

The board's pair is `/count` and `/led`; the rest belongs to the node
itself. Read one counter value:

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

![Terminal echoing the LED topic beside the board](artwork/tutorial-08-host-node-led.png)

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

## Capturing the screenshots

The illustrations above are placeholders: the [shot
list](tutorial-screenshots.md) names each state and file name for the
pass that captures them on a real machine.
