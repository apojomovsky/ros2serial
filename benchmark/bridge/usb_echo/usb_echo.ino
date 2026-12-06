// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Echoes /cmd_vel to /echo_vel for the USB-serial latency run of ticket
// 719. The latency probe publishes a Twist whose linear.x carries the
// sample index and matches the echo by it, so the sketch forwards the
// message unchanged. Flash with the Arduino IDE or arduino-cli, then run
// benchmark/bridge/usb_latency.sh against the board's port.
#include <ros2serial.h>
#include <geometry_msgs/msg/twist.hpp>

r2s::Node node("usb_echo");
r2s::Publisher<geometry_msgs::msg::Twist> echo_pub(node, "echo_vel");

void on_cmd_vel(const geometry_msgs::msg::Twist &msg)
{
    echo_pub.publish(msg);
}
r2s::Subscription<geometry_msgs::msg::Twist> cmd_sub(node, "cmd_vel", on_cmd_vel);

void setup()
{
    node.begin(Serial, 115200);
}

void loop()
{
    node.spin_some();
}
