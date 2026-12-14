// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Minimal Arduino example: the runtime API on Uno and Mega, publishing
 * battery and reacting to cmd_vel. The topics are registered while the
 * firmware runs, so the example needs no r2s.yaml and no generated output;
 * the library ships the runtime layer and the bundled message types. */

#include <ros2serial.h>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/twist.hpp>

/* The board hooks the sketch calls. A real firmware drives the motors and
 * reads the battery from its own hardware, so the example keeps them
 * empty and stands in for that hardware. */
static void set_motors(double linear, double angular)
{
    (void)linear;
    (void)angular;
}

static float read_battery(void)
{
    return 0.0f;
}

r2s::Node node("base_controller");
r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { set_motors(msg.linear.x, msg.angular.z); }
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);

std_msgs::msg::Float32 battery;

void setup() { node.begin(Serial, 115200); }
void loop()
{
    // A refused registration left the node unconnected, so there is nothing to send.
    if (node.registration_error()) {
        return;
    }
    battery.data = read_battery();
    // A fresh reading supersedes the last every loop, so a dropped frame
    // needs no retry: the next loop publishes again.
    r2s_status_t pub_rc = battery_pub.publish(battery);
    (void)pub_rc;
    node.spin_some();
}
