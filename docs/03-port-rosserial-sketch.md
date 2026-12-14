# Port a rosserial sketch to the native C++ API

ros2serial ships one C++ API: `r2s::Node`, `r2s::Publisher<T>`,
`r2s::Subscription<T>`, `r2s::Service<T>`, `r2s::Client<T>` and
`r2s::action::Server<T>`, named after `rclcpp`. The rosserial-compatible layer
(`#include <ros2serial/ros.h>`, `ros::NodeHandle`, `advertise`, `subscribe`,
`spinOnce`) is gone, and with it the rosserial-style message headers such as
`ros2serial/std_msgs/Float32.h`. This page is the whole of the port: the
renames below, the rules after them that are not a rename, and one sketch
before and after.

`ros2serial.h` and the X-macro rows, and the C API, are unchanged. The bridge,
the baud rate and the ROS 2 side of the system are unchanged too: the port is
firmware work alone.

## 1. What changes in almost every port

- `#include <ros2serial.h>` replaces the rosserial bundle header, and each
  message header moves under its ROS 2 name:
  `ros2serial/std_msgs/Float32.h` becomes `<std_msgs/msg/float32.hpp>`, and
  likewise for every other type.
- `r2s::Node node("name")` replaces the node handle. The name is what the
  bridge shows.
- Registration moves into the constructor: `advertise` becomes
  `r2s::Publisher<T> pub(node, "topic")`, and `subscribe` becomes
  `r2s::Subscription<T> sub(node, "topic", on_msg)` with a free function or a
  capture-less lambda as the callback.
- `node.spin_some()` replaces `spinOnce()`. Call it as often as the old loop
  did.
- Types move under their ROS 2 scope: `std_msgs::Float32` becomes
  `std_msgs::msg::Float32`, `sensor_msgs::JointState` becomes
  `sensor_msgs::msg::JointState`, and likewise for every other type.

## 2. The rules that are not a rename

### ROS 1 to ROS 2 message fields

The native types are the ROS 2 definitions, so a ROS 1 sketch's field names
change. `Header` has no `seq`, and a stamp carries `sec` and `nanosec`:

```cpp
#include <stdio.h>

#include <ros2serial.h>

#include <std_msgs/msg/header.hpp>

void fill_frame(std_msgs::msg::Header &msg)
{
    msg.stamp.sec = 12;
    msg.stamp.nanosec = 500000000u;
    (void)snprintf(msg.frame_id, sizeof msg.frame_id, "%s", "base_link");
}
```

An `int64` ROS 1 field that became `int32` in ROS 2 keeps the ROS 2 width. Check
the field against the installed definition when a sketch was written for a
different distro.

### Strings and arrays are bounded

A ROS 1 `char *` becomes a bounded NUL-terminated `char[N]`, and a pointer
plus length becomes fixed storage plus a `size` field. Copy into the storage
and set the count beside the elements; never assign a pointer. A count past
the storage fails the publish instead of truncating it. The [firmware
guide](firmware.md#message-storage-and-limits) states the rule,
`ros2 run r2s_gen r2s-gen limits` prints every bound with its source, and
[message bounds](message-bounds.md) says how to change one.

### Services, parameters and actions need their flag

Each optional channel is a build input, defined in every firmware translation
unit as well as the sketch: `R2S_WITH_SERVICES` for `r2s::Service` and
`r2s::Client`, `R2S_WITH_PARAMS` for the parameter table, `R2S_WITH_ACTIONS`
for `r2s::action::Server`, and `R2S_WITH_LOG` for the log macros. Without
`R2S_WITH_LOG` the macros compile out, so a sketch that logs still builds for
a firmware without the channel. [Enabling a
channel](services-and-parameters.md#enabling-a-channel) carries the exact
compile lines, including the smaller frame limit the services channel needs on
an Uno. A sketch that names a channel without its flag fails to build with a
message naming the flag.

### The publish result

The old `publish` returned `0` for sent and `-1` for anything else. The native
call returns the status that says which refusal happened: the [firmware
guide](firmware.md#declare-your-interface) names the common codes and says
when to retry, and the [design](00-design.md) records the host-rejection code
beside the registration rule in its C++ (P0) section.

### Registration happens before the first spin

Every publisher, subscription, service and client registers in its
constructor, and the first `spin_some()` closes the table. A declaration after
that sets the node's registration error, so a sketch declares its interface
before the first spin and keeps the objects at file scope, as in a rosserial
sketch. The [firmware guide](firmware.md#declare-your-interface) states the
rule.

### Time and duration arithmetic

`ros::Time` and `ros::Duration` carried `toSec`, `fromSec`, `toNsec`,
`fromNSec` and the operators. The native types are plain structures, so a port
that did arithmetic turns it into integer nanoseconds:

```cpp
#include <stdint.h>

#include <ros2serial.h>

#include <builtin_interfaces/msg/time.hpp>

int64_t time_ns(const builtin_interfaces::msg::Time &stamp)
{
    return (int64_t)stamp.sec * 1000000000 + (int64_t)stamp.nanosec;
}

builtin_interfaces::msg::Time stamp_between(
    const builtin_interfaces::msg::Time &from, uint32_t offset_ms)
{
    builtin_interfaces::msg::Time out;
    int64_t total = time_ns(from) + (int64_t)offset_ms * 1000000;

    out.sec = (int32_t)(total / 1000000000);
    out.nanosec = (uint32_t)(total % 1000000000);
    return out;
}
```

`r2s_now()` returns the same shared clock the old `nh.now()` read, as a
`r2s_time_t` with `sec` and `nanosec`.

### tf broadcasting

One publisher on `tf` carrying `tf2_msgs::msg::TFMessage` replaces the
broadcaster. The bridge refuses absolute names, so the sketch announces the
relative `tf` and the launch file remaps it to `/tf` where the graph needs
the global name (`remappings:='tf:=/tf'`). The bundled message holds a
single transform:

```cpp
#include <stdio.h>

#include <ros2serial.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

r2s::Node node("tf_demo");
r2s::Publisher<tf2_msgs::msg::TFMessage> tf_pub(node, "tf");

void broadcast(float x)
{
    tf2_msgs::msg::TFMessage tf;

    tf.transforms.size = 1u;
    tf.transforms.data[0].header.stamp.sec = 1;
    tf.transforms.data[0].header.stamp.nanosec = 0u;
    (void)snprintf(tf.transforms.data[0].header.frame_id,
        sizeof tf.transforms.data[0].header.frame_id, "%s", "base_link");
    (void)snprintf(tf.transforms.data[0].child_frame_id,
        sizeof tf.transforms.data[0].child_frame_id, "%s", "gripper");
    tf.transforms.data[0].transform.translation.x = x;
    tf.transforms.data[0].transform.rotation.w = 1.0;
    tf_pub.publish(tf);
}
```

Publish a `TFMessage` per transform set; the array bound is part of the bundled
type, so a wider set needs a wider bound in your own message definitions.

### Parameters

The MCU declares its table once, before the first spin, and reads the live
values by index:

```cpp
#define R2S_WITH_PARAMS 1

#include <ros2serial.h>

#include <r2s/r2s_params.h>

#include <std_msgs/msg/string.hpp>

static char s_label[17];
static r2s_param_t s_params[2];

r2s::Node node("params_demo");
r2s::Publisher<std_msgs::msg::String> label_pub(node, "label");

void report_param()
{
    const r2s_param_t *led;

    s_params[0].name = "led";
    s_params[0].type = R2S_PARAM_BOOL;
    s_params[0].initial.b = 1u;
    s_params[1].name = "label";
    s_params[1].type = R2S_PARAM_STRING;
    s_params[1].bound = 16u;
    s_params[1].initial.s = "hello";
    s_params[1].value.s = s_label;
    (void)r2s_params_configure(s_params, 2);
    led = r2s_params_get(0);
    if (led != 0 && led->value.b != 0u) {
        R2S_LOG_INFO("led is on");
    }
}
```

`r2s_params_configure` copies each default into its live value, and the session
writes the live value as the bridge delivers a set. The table must outlive the
firmware run, as above.

## 3. One sketch, before and after

The before sketch is a rosserial sketch as the removed layer accepted it: it
publishes `battery`, echoes `cmd_vel` and logs on connect. It is here for
comparison and does not compile against this tree.

<!-- snippet: skip until #701: the removed layer, kept for contrast; no header in this tree accepts it -->
```cpp
#include <ros.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Twist.h>

ros::NodeHandle nh;
std_msgs::Float32 battery;
ros::Publisher battery_pub("battery", &battery);

void on_cmd_vel(const geometry_msgs::Twist &msg)
{
    (void)msg;
}
ros::Subscriber<geometry_msgs::Twist> cmd_vel_sub("cmd_vel", &on_cmd_vel);

void setup()
{
    nh.initNode();
    nh.advertise(battery_pub);
    nh.subscribe(cmd_vel_sub);
    nh.loginfo("boot");
}

void loop()
{
    battery.data = 1.0f;
    battery_pub.publish(&battery);
    nh.spinOnce();
}
```

The after sketch is the same firmware on the native API. The includes, the
node, the two registrations, the log call and the spin change; the topic names
and the publish body do not.

```cpp
#include <Arduino.h>

#include <ros2serial.h>

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>

r2s::Node node("battery_node");
r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

void on_cmd_vel(const geometry_msgs::msg::Twist &msg)
{
    (void)msg;
}
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);

void setup()
{
    node.begin(Serial, 115200);
    R2S_LOG_INFO("boot");
}

void loop()
{
    std_msgs::msg::Float32 battery;

    battery.data = 1.0f;
    battery_pub.publish(battery);
    node.spin_some();
}
```

The sketch is now named where the old one announced as `rosserial`: the bridge
shows `battery_node`, and the topics keep their names. Porting several sketches
onto one board's link would collide, so keep one node name per firmware.

## 4. Prove the port builds

Compile the sketch as the [firmware guide](firmware.md#compile-your-sketch)
shows, passing the channel flag and the smaller frame limit from [services and
parameters](services-and-parameters.md#enabling-a-channel) when the port keeps
a service or a parameter table. Then upload with Arduino CLI as in the
[README](../README.md) walkthrough.

If the sketch compiles and the bridge reports the handshake, the port is done:
`ros2 topic echo /battery std_msgs/msg/Float32 --once` prints the samples the
old sketch sent.
