// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Button on the runtime API: a debounced Bool publisher on button.
 * Pin 2 is active low with its pull-up, true means pressed.
 * Try it with: ros2 topic echo /button std_msgs/msg/Bool
 * (bridge launch as in the README walkthrough). */

#include <ros2serial.h>
#include <std_msgs/msg/bool.hpp>

r2s::Node node("button");
r2s::Publisher<std_msgs::msg::Bool> button_pub(node, "button");

static uint8_t s_stable;
static uint8_t s_last;
static unsigned long s_since;

void setup()
{
    pinMode(2, INPUT_PULLUP);
    s_stable = s_last = (uint8_t)digitalRead(2);
    s_since = millis();
    node.begin(Serial, 115200);
}
void loop()
{
    uint8_t reading = (uint8_t)digitalRead(2);
    std_msgs::msg::Bool msg = std_msgs::msg::Bool::zeroed();

    // A refused registration left the node unconnected, so there is nothing to send.
    if (node.registration_error()) {
        return;
    }
    if (reading != s_last) {
        s_since = millis();
    }
    s_last = reading;
    // The edge waits for the link: publishing while unconnected only
    // reports an error, and the next loop retries once connected.
    if (reading != s_stable && (millis() - s_since) > 20u && node.connected()) {
        msg.data = (uint8_t)(reading == LOW ? 1u : 0u);
        if (button_pub.publish(msg) == R2S_OK) {
            s_stable = reading;
        }
    }
    node.spin_some();
}
