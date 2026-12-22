// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Range on the runtime API: a sonar-style Range publisher on range.
 * The reading stands in for the hardware, fixed at one metre.
 * Try it with: ros2 topic echo /range sensor_msgs/msg/Range --once
 * (bridge launch as in the README walkthrough). */

#include <ros2serial.h>
#include <sensor_msgs/msg/range.hpp>

r2s::Node node("range");
r2s::Publisher<sensor_msgs::msg::Range> range_pub(node, "range");

static float read_sonar(void) { return 1.0f; }

static unsigned long s_last_pub;

void setup() { node.begin(Serial, 115200); }
void loop()
{
    // A refused registration left the node unconnected, so there is nothing to send.
    if (node.registration_error()) {
        return;
    }
    node.spin_some();
    const unsigned long now = millis();
    // Off the link there is nothing to send: the deadline resets, so the
    // reconnect waits a full period instead of replaying the gap.
    if (!node.connected()) {
        s_last_pub = now;
        return;
    }
#ifdef R2S_WITH_TIME
    // An unsynced stamp reads zero, so the reading waits for the host to
    // anchor the clock instead of publishing a zero stamp.
    if (!node.time_synced()) {
        s_last_pub = now;
        return;
    }
#endif
    // Ten hertz is plenty for a sonar reading; a publish every loop
    // would flood the link and hit TX_BUSY instead.
    if (now - s_last_pub < 100u) {
        return;
    }
    sensor_msgs::msg::Range msg = sensor_msgs::msg::Range::zeroed();

#ifdef R2S_WITH_TIME
    msg.header.stamp = node.stamp();
#else
    msg.header.stamp.sec = 0;
    msg.header.stamp.nanosec = 0u;
#endif
    msg.header.frame_id[0] = '\0';
    msg.radiation_type = 0u;
    msg.field_of_view = 0.26f;
    msg.min_range = 0.02f;
    msg.max_range = 4.0f;
    msg.range = read_sonar();
    msg.variance = 0.0f;
    // A fresh reading supersedes the last, so a refused frame waits for
    // the next period instead of blocking the link.
    if (range_pub.publish(msg) == R2S_OK) {
        s_last_pub = now;
    }
}
