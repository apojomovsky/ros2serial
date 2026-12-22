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
