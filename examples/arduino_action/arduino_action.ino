// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Arduino action example: the action server API on Uno and Mega, running
 * one goal. The action is the bundled LookupTransform action, so the goal,
 * result and feedback and the announced type come from the generated
 * header and the sketch names none of them. The sketch builds with
 * R2S_WITH_ACTIONS, which the bundled flags leave out. RAM cost: measured
 * by scripts/build-examples.sh. */

#include <ros2serial.h>

#include <string.h>

#include <r2s/action.hpp>
#include <tf2_msgs/action/lookup_transform.hpp>

/* The running goal, held between the accepted callback and the terminal
 * call, and the feedbacks sent so far. */
static r2s::action::ServerGoalHandle<tf2_msgs::action::LookupTransform> *s_goal = nullptr;
static uint8_t s_feedbacks = 0u;

r2s::action::GoalResponse on_spin_goal(const tf2_msgs::action::LookupTransform::Goal &goal)
{
    /* An empty target frame names no frame, so the example refuses it the
     * way a real server refuses a goal it cannot serve. */
    if (goal.target_frame[0] == '\0') {
        return r2s::action::GoalResponse::REJECT;
    }
    return r2s::action::GoalResponse::ACCEPT_AND_EXECUTE;
}

r2s::action::CancelResponse on_spin_cancel(const tf2_msgs::action::LookupTransform::Goal &goal)
{
    (void)goal;
    return r2s::action::CancelResponse::ACCEPT;
}

void on_spin_accepted(r2s::action::ServerGoalHandle<tf2_msgs::action::LookupTransform> &handle)
{
    s_goal = &handle;
    s_feedbacks = 0u;
}

void on_spin_lost(r2s::action::ServerGoalHandle<tf2_msgs::action::LookupTransform> &handle)
{
    /* The link dropped the running goal, so the sketch lets go of the
     * work the handle no longer tracks. */
    if (s_goal == &handle) {
        s_goal = nullptr;
        s_feedbacks = 0u;
    }
}

r2s::Node node("base_controller");
r2s::action::Server<tf2_msgs::action::LookupTransform> spin(node, "spin", on_spin_goal,
                                                            on_spin_cancel, on_spin_accepted,
                                                            on_spin_lost);

/* The feedback and result the goal answers with live here, not in loop()'s
 * frame: the result is a whole TransformStamped, and the Uno's 2 KB of RAM
 * leaves no room for it on the stack beside the codec's own frames. */
static tf2_msgs::action::LookupTransform::Feedback s_feedback;
static tf2_msgs::action::LookupTransform::Result s_result;

/* The last feedback's tick: ten hertz bounds the feedback, so a goal
 * never floods the link faster than the other examples publish. */
static unsigned long s_last_fb;

void setup() { node.begin(Serial, 115200); }
void loop()
{
    // A refused registration left the node unconnected, so there is nothing to send.
    if (node.registration_error()) {
        return;
    }
    node.spin_some();
    if (s_goal == nullptr || !s_goal->is_active()) {
        /* A dropped goal reads inactive past the link loss, so the
         * sketch stops the work instead of running it past the host. */
        s_goal = nullptr;
        return;
    }
    // Off the link there is nothing to send; the lost callback drops the
    // goal once the session notices, and the branch above stops the work.
    if (!node.connected()) {
        return;
    }
    if (s_goal->is_canceling()) {
        /* The wire form is the whole message, so every field starts known:
         * an unset stamp would ride the frame as stack bytes. */
        memset(&s_result, 0, sizeof s_result);
        r2s_status_t cancel_rc = s_goal->canceled(s_result);
        (void)cancel_rc;
        s_goal = nullptr;
        return;
    }
    // The goal paces its feedback like the other examples pace their
    // readings; a dropped one only delays the count below.
    if (millis() - s_last_fb < 100u) {
        return;
    }
    s_last_fb = millis();
    memset(&s_feedback, 0, sizeof s_feedback);
    r2s_status_t fb_rc = s_goal->publish_feedback(s_feedback);
    (void)fb_rc;
    s_feedbacks++;
    if (s_feedbacks < 3u) {
        return;
    }
    /* The result carries a fixed transform, so the example shows a payload a
     * client reads rather than a zeroed one. */
    memset(&s_result, 0, sizeof s_result);
    s_result.transform.transform.translation.x = 1.0;
    s_result.transform.transform.translation.y = 2.0;
    s_result.transform.transform.translation.z = 3.0;
    s_result.transform.transform.rotation.w = 1.0;
    r2s_status_t res_rc = s_goal->succeed(s_result);
    (void)res_rc;
    s_goal = nullptr;
}
