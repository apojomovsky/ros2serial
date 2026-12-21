# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The runtime sketches pace their publishes and hold them off the link.

Each case compiles the real sketch against a stub core with an explicit
clock, link and publisher, then drives loop() across ticks: nothing
publishes while unconnected or past a refused registration, a paced
sketch sends at most one frame per period, and a refused frame waits for
the next period instead of blocking the link. The range case also
compiles with R2S_WITH_TIME and holds its reading until the clock syncs,
so time sync never carries a zero stamp.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

STUB = r"""
#pragma once
#include <stdint.h>
#include <string.h>
#define LOW 0
#define HIGH 1
#define INPUT_PULLUP 2
#define OUTPUT 1
#define LED_BUILTIN 13
#define R2S_OK 0
typedef int r2s_status_t;
unsigned long clock_ms = 0;
int input = HIGH, Serial = 0;
int written_pin = -1, written_value = -1;
unsigned spins = 0;
bool online = false, busy = false, reg_error = false, synced = false;
int32_t stamp_sec = 0;
uint32_t stamp_nsec = 0;
unsigned service_calls = 0;
bool service_ok = true;
unsigned long millis() { return clock_ms; }
int digitalRead(int) { return input; }
void digitalWrite(int pin, int value) { written_pin = pin; written_value = value; }
void pinMode(int, int) {}
uint8_t TCCR1A = 0, TCCR1B = 0;
uint16_t ICR1 = 0, OCR1A = 0;
#define COM1A1 7
#define WGM11 1
#define WGM13 4
#define WGM12 3
#define CS11 1
namespace builtin_interfaces { namespace msg {
struct Time {
    int32_t sec;
    uint32_t nanosec;
};
} }
namespace r2s {
class Node {
public:
    Node(const char *) {}
    void begin(int, unsigned long) {}
    bool connected() { return online; }
    bool registration_error() { return reg_error; }
    void spin_some() { ++spins; }
    builtin_interfaces::msg::Time stamp() const {
        builtin_interfaces::msg::Time out{};
        out.sec = stamp_sec;
        out.nanosec = stamp_nsec;
        return out;
    }
    bool time_synced() const { return synced; }
};
template<class T> class Publisher {
public:
    Publisher() {}
    Publisher(Node &, const char *) {}
    int publish(const T &msg) {
        ++attempts_;
        if (!online) { return 1; }
        if (busy) { return 1; }
        ++count_;
        last_tick_ = clock_ms;
        last_ = msg;
        return R2S_OK;
    }
    static unsigned count_;
    static unsigned attempts_;
    static unsigned long last_tick_;
    static T last_;
};
template<class T> unsigned Publisher<T>::count_ = 0;
template<class T> unsigned Publisher<T>::attempts_ = 0;
template<class T> unsigned long Publisher<T>::last_tick_ = 0;
template<class T> T Publisher<T>::last_ = T{};
template<class T> class Subscription {
public:
    typedef void (*Cb)(const T &);
    Subscription() {}
    Subscription(Node &, const char *, Cb callback) { saved_ = callback; }
    static Cb saved_;
};
template<class T> typename Subscription<T>::Cb Subscription<T>::saved_ = nullptr;
}
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/range.hpp"
#ifdef R2S_TOPICS
#define R2S_X_OBJECT(KIND, ...) R2S_X_OBJECT_##KIND(__VA_ARGS__)
#define R2S_X_OBJECT_Publisher(CTYPE, ONAME, TOPIC) ::r2s::Publisher<CTYPE> ONAME;
#define R2S_X_OBJECT_Subscription(CTYPE, ONAME, TOPIC, CB) ::r2s::Subscription<CTYPE> ONAME;
R2S_TOPICS(R2S_X_OBJECT)
#endif
"""

BOOL_HPP = r"""
#pragma once
#include <stdint.h>
namespace std_msgs { namespace msg {
struct Bool {
    uint8_t data;
    static Bool zeroed() { Bool out{}; return out; }
};
} }
"""

FLOAT32_HPP = r"""
#pragma once
namespace std_msgs { namespace msg {
struct Float32 {
    float data;
    static Float32 zeroed() { Float32 out{}; return out; }
};
} }
"""

STRING_HPP = r"""
#pragma once
namespace std_msgs { namespace msg {
struct String {
    char data[32];
    static String zeroed() { String out{}; return out; }
};
} }
"""

UINT32_HPP = r"""
#pragma once
#include <stdint.h>
namespace std_msgs { namespace msg {
struct UInt32 {
    uint32_t data;
    static UInt32 zeroed() { UInt32 out{}; return out; }
};
} }
"""

TWIST_HPP = r"""
#pragma once
namespace geometry_msgs { namespace msg {
struct Twist {
    struct {
        double x;
        double y;
        double z;
    } linear, angular;
};
} }
"""

RANGE_HPP = r"""
#pragma once
#include <stdint.h>
namespace sensor_msgs { namespace msg {
struct Range {
    struct {
        builtin_interfaces::msg::Time stamp;
        char frame_id[32];
    } header;
    uint8_t radiation_type;
    float field_of_view;
    float min_range;
    float max_range;
    float range;
    float variance;
    static Range zeroed() { Range out{}; return out; }
};
} }
"""

TRIGGER_HPP = r"""
#pragma once
#include <stdint.h>
namespace std_srvs { namespace srv {
struct Trigger {
    struct Request {
        uint8_t structure_needs_at_least_one_member;
    };
    struct Response {
        uint8_t success;
        char message[17];
    };
};
} }
"""

LOOKUP_HPP = r"""
#pragma once
namespace tf2_msgs { namespace action {
struct LookupTransform {
    struct Goal {
        char target_frame[32];
        char source_frame[32];
    };
    struct Feedback {
        uint8_t pad[8];
    };
    struct Result {
        struct {
            struct {
                struct {
                    double x;
                    double y;
                    double z;
                } translation;
                struct {
                    double x;
                    double y;
                    double z;
                    double w;
                } rotation;
            } transform;
        } transform;
    };
};
} }
"""

SERVICE_HPP = r"""
#pragma once
#include <stdint.h>
namespace r2s {
template<class T> class Service {
public:
    typedef void (*Cb)(const typename T::Request &, typename T::Response &);
    Service(Node &, const char *, Cb callback) { invoke_ = callback; }
    static Cb invoke_;
};
template<class T> typename Service<T>::Cb Service<T>::invoke_ = nullptr;
template<class T> class Client {
public:
    Client(Node &, const char *) {}
    bool call(const typename T::Request &, typename T::Response &res) {
        ++calls_;
        if (!online) { return false; }
        res = scripted_;
        return scripted_ok_;
    }
    static unsigned calls_;
    static typename T::Response scripted_;
    static bool scripted_ok_;
};
template<class T> unsigned Client<T>::calls_ = 0;
template<class T> typename T::Response Client<T>::scripted_ = typename T::Response{};
template<class T> bool Client<T>::scripted_ok_ = true;
}
"""

ACTION_HPP = r"""
#pragma once
bool goal_active = false, goal_canceling = false, feedback_busy = false;
unsigned feedback_count = 0, feedback_attempts_ = 0, succeed_count = 0, cancel_count = 0;
unsigned long feedback_tick_ = 0;
namespace r2s { namespace action {
enum class GoalResponse { REJECT, ACCEPT_AND_EXECUTE };
enum class CancelResponse { ACCEPT };
template<class T> class ServerGoalHandle {
public:
    bool is_active() const { return goal_active; }
    bool is_canceling() const { return goal_canceling; }
    r2s_status_t publish_feedback(const typename T::Feedback &) {
        ++feedback_attempts_;
        if (!online || feedback_busy) { return 1; }
        ++feedback_count;
        feedback_tick_ = clock_ms;
        return R2S_OK;
    }
    r2s_status_t succeed(const typename T::Result &msg) {
        if (!online) { return 1; }
        ++succeed_count;
        last_result() = msg;
        return R2S_OK;
    }
    r2s_status_t abort(const typename T::Result &) { return R2S_OK; }
    r2s_status_t canceled(const typename T::Result &) {
        ++cancel_count;
        return R2S_OK;
    }
    static typename T::Result & last_result();
};
template<class T> typename T::Result & ServerGoalHandle<T>::last_result() {
    static typename T::Result out{};
    return out;
}
template<class T> class Server {
public:
    typedef GoalResponse (*GoalCb)(const typename T::Goal &);
    typedef CancelResponse (*CancelCb)(const typename T::Goal &);
    typedef void (*AcceptCb)(ServerGoalHandle<T> &);
    typedef void (*LostCb)(ServerGoalHandle<T> &);
    Server(Node &, const char *, GoalCb goal, CancelCb cancel, AcceptCb accepted, LostCb lost) {
        goal_cb_ = goal;
        cancel_cb_ = cancel;
        accept_cb_ = accepted;
        lost_cb_ = lost;
    }
    static GoalCb goal_cb_;
    static CancelCb cancel_cb_;
    static AcceptCb accept_cb_;
    static LostCb lost_cb_;
};
template<class T> typename Server<T>::GoalCb Server<T>::goal_cb_ = nullptr;
template<class T> typename Server<T>::CancelCb Server<T>::cancel_cb_ = nullptr;
template<class T> typename Server<T>::AcceptCb Server<T>::accept_cb_ = nullptr;
template<class T> typename Server<T>::LostCb Server<T>::lost_cb_ = nullptr;
} }
"""

HEADERS = {
    'ros2serial.h': STUB,
    'std_msgs/msg/bool.hpp': BOOL_HPP,
    'std_msgs/msg/float32.hpp': FLOAT32_HPP,
    'std_msgs/msg/string.hpp': STRING_HPP,
    'std_msgs/msg/u_int32.hpp': UINT32_HPP,
    'geometry_msgs/msg/twist.hpp': TWIST_HPP,
    'sensor_msgs/msg/range.hpp': RANGE_HPP,
    'std_srvs/srv/trigger.hpp': TRIGGER_HPP,
    'tf2_msgs/action/lookup_transform.hpp': LOOKUP_HPP,
    'r2s/service.hpp': SERVICE_HPP,
    'r2s/action.hpp': ACTION_HPP,
}


def _drive_sketch(tmp_path, sketch, body, defines=()):
    """Compile one real sketch against the stub core and run body in main."""
    for name, text in HEADERS.items():
        target = tmp_path / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text)
    source = tmp_path / 'test.cpp'
    source.write_text('#include "' + str(ROOT / sketch) + '"\n' + body)
    program = tmp_path / 'test'
    compiled = subprocess.run(
        ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-I', str(tmp_path)]
        + ['-D' + define for define in defines]
        + [str(source), '-o', str(program)],
        capture_output=True,
        text=True,
    )
    assert compiled.returncode == 0, compiled.stderr
    result = subprocess.run([str(program)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


def test_hello_paces_greetings_and_holds_them_off_the_link(tmp_path):
    """A greeting leaves twice a second, never while unconnected."""
    body = r"""
#include <cassert>
#include <cstring>
int main() {
    setup();
    loop(); assert(r2s::Publisher<std_msgs::msg::String>::count_ == 0);
    online = true; clock_ms = 100; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 0);
    clock_ms = 500; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 1);
    assert(strcmp(r2s::Publisher<std_msgs::msg::String>::last_.data, "hello 0") == 0);
    clock_ms = 600; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 1);
    busy = true; clock_ms = 1000; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 1);
    busy = false; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 1);
    clock_ms = 1500; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 2);
    assert(strcmp(r2s::Publisher<std_msgs::msg::String>::last_.data, "hello 1") == 0);
    online = false; clock_ms = 2000; loop();
    assert(r2s::Publisher<std_msgs::msg::String>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::String>::attempts_ == 3);
    reg_error = true; online = true; unsigned before = spins; loop();
    assert(spins == before);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_hello/arduino_hello.ino', body)


def test_tutorial_paces_its_counter_and_holds_it_off_the_link(tmp_path):
    """The counter leaves twice a second and only counts sent frames."""
    body = r"""
#include <cassert>
int main() {
    setup();
    loop(); assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 0);
    online = true; clock_ms = 100; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 0);
    clock_ms = 500; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 1);
    assert(r2s::Publisher<std_msgs::msg::UInt32>::last_.data == 0);
    clock_ms = 600; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 1);
    busy = true; clock_ms = 1000; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 1);
    busy = false; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 1);
    clock_ms = 1500; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::UInt32>::last_.data == 1);
    online = false; clock_ms = 2000; loop();
    assert(r2s::Publisher<std_msgs::msg::UInt32>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::UInt32>::attempts_ == 3);
    r2s::Subscription<std_msgs::msg::Bool>::saved_(std_msgs::msg::Bool{1});
    assert(written_value == HIGH);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_tutorial/arduino_tutorial.ino', body)


def test_minimal_paces_battery_and_retries_a_busy_link(tmp_path):
    """Battery leaves at ten hertz; a refused frame waits for the next period."""
    body = r"""
#include <cassert>
int main() {
    setup();
    loop(); assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 0);
    online = true; clock_ms = 50; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 0);
    clock_ms = 100; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 1);
    clock_ms = 150; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 1);
    busy = true; clock_ms = 200; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 1);
    busy = false; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 2);
    online = false; clock_ms = 1000; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::Float32>::attempts_ == 3);
    online = true; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 2);
    clock_ms = 1100; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 3);
    reg_error = true; unsigned before = spins; loop();
    assert(spins == before);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_minimal/arduino_minimal.ino', body)


def test_static_paces_battery_like_the_runtime_sketch(tmp_path):
    """The static sketch keeps the runtime one's cadence and link gate."""
    body = r"""
#include <cassert>
int main() {
    setup();
    loop(); assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 0);
    online = true; clock_ms = 50; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 0);
    clock_ms = 100; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 1);
    busy = true; clock_ms = 200; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 1);
    busy = false; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 2);
    online = false; clock_ms = 1000; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::Float32>::attempts_ == 3);
    online = true; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 2);
    clock_ms = 1100; loop();
    assert(r2s::Publisher<std_msgs::msg::Float32>::count_ == 3);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_static/arduino_static.ino', body)


def test_button_holds_edges_off_the_link_and_retries_a_busy_one(tmp_path):
    """A debounced edge publishes once, waiting out both a busy port and the link."""
    body = r"""
#include <cassert>
int main() {
    setup();
    online = true; clock_ms = 100; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 0);
    input = LOW; clock_ms = 110; loop();
    clock_ms = 125; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 0);
    clock_ms = 135; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 1);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 1);
    input = HIGH; clock_ms = 150; loop();
    clock_ms = 180; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 0);
    busy = true; input = LOW; clock_ms = 300; loop();
    clock_ms = 330; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 2);
    busy = false; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 3);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 1);
    online = false; input = HIGH; clock_ms = 500; loop();
    clock_ms = 600; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 3);
    assert(r2s::Publisher<std_msgs::msg::Bool>::attempts_ == 4);
    online = true; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 4);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 0);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_button/arduino_button.ino', body)


def test_button_led_repeats_state_on_a_period_and_holds_it_off_the_link(tmp_path):
    """State repeats ten times a second for late joiners, never off the link."""
    body = r"""
#include <cassert>
int main() {
    setup();
    loop(); assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 0);
    online = true; clock_ms = 50; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 0);
    clock_ms = 100; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 1);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 0);
    input = LOW; clock_ms = 110; loop();
    clock_ms = 120; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 1);
    clock_ms = 200; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 2);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 1);
    busy = true; clock_ms = 300; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 2);
    busy = false; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 3);
    online = false; clock_ms = 1000; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 3);
    assert(r2s::Publisher<std_msgs::msg::Bool>::attempts_ == 4);
    online = true; loop();
    assert(r2s::Publisher<std_msgs::msg::Bool>::count_ == 4);
    assert(r2s::Publisher<std_msgs::msg::Bool>::last_.data == 1);
    std_msgs::msg::Bool on{1};
    r2s::Subscription<std_msgs::msg::Bool>::saved_(on);
    assert(written_value == HIGH);
    reg_error = true; unsigned before = spins; loop();
    assert(spins == before);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_button_led/arduino_button_led.ino', body)


def test_range_paces_readings_and_holds_them_off_the_link(tmp_path):
    """The sonar reading leaves at ten hertz, never while unconnected."""
    body = r"""
#include <cassert>
int main() {
    setup();
    loop(); assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 0);
    online = true; clock_ms = 50; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 0);
    clock_ms = 100; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 1);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::last_.range == 1.0f);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::last_.radiation_type == 0);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::last_.header.stamp.sec == 0);
    clock_ms = 150; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 1);
    busy = true; clock_ms = 200; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 1);
    busy = false; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 2);
    online = false; clock_ms = 1000; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 2);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::attempts_ == 3);
    online = true; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 2);
    clock_ms = 1100; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 3);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_range/arduino_range.ino', body)


def test_range_holds_a_zero_stamp_until_the_clock_syncs(tmp_path):
    """With the time channel the reading waits for the host's clock."""
    body = r"""
#include <cassert>
int main() {
    setup();
    online = true; clock_ms = 100; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 0);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::attempts_ == 0);
    synced = true; stamp_sec = 123; stamp_nsec = 456; clock_ms = 200; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 1);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::last_.header.stamp.sec == 123);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::last_.header.stamp.nanosec == 456);
    synced = false; clock_ms = 200; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 1);
    assert(r2s::Publisher<sensor_msgs::msg::Range>::attempts_ == 1);
    synced = true; clock_ms = 250; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 1);
    clock_ms = 300; loop();
    assert(r2s::Publisher<sensor_msgs::msg::Range>::count_ == 2);
}
"""
    _drive_sketch(
        tmp_path, 'examples/arduino_range/arduino_range.ino', body, defines=('R2S_WITH_TIME',)
    )


def test_blink_drives_the_led_and_sends_nothing(tmp_path):
    """The subscribe-only sketch spins the link and never publishes."""
    body = r"""
#include <cassert>
int main() {
    setup();
    reg_error = true; unsigned before = spins; loop();
    assert(spins == before);
    reg_error = false; online = true; loop();
    assert(spins == before + 1);
    std_msgs::msg::Bool on{1};
    r2s::Subscription<std_msgs::msg::Bool>::saved_(on);
    assert(written_pin == LED_BUILTIN && written_value == HIGH);
    std_msgs::msg::Bool off{0};
    r2s::Subscription<std_msgs::msg::Bool>::saved_(off);
    assert(written_value == LOW);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_blink/arduino_blink.ino', body)


def test_servo_clamps_the_angle_and_sends_nothing(tmp_path):
    """The actuator sketch maps its topic to the pulse and never publishes."""
    body = r"""
#include <cassert>
int main() {
    setup();
    assert(ICR1 == 40000u);
    std_msgs::msg::Float32 mid{90.0f};
    r2s::Subscription<std_msgs::msg::Float32>::saved_(mid);
    assert(OCR1A == 3000u);
    std_msgs::msg::Float32 over{200.0f};
    r2s::Subscription<std_msgs::msg::Float32>::saved_(over);
    assert(OCR1A == 4000u);
    std_msgs::msg::Float32 under{-10.0f};
    r2s::Subscription<std_msgs::msg::Float32>::saved_(under);
    assert(OCR1A == 2000u);
    reg_error = true; unsigned before = spins; loop();
    assert(spins == before);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_servo/arduino_servo.ino', body)


def test_service_spaces_its_calls_and_holds_them_off_the_link(tmp_path):
    """The trigger call leaves every five seconds, never while unconnected."""
    body = r"""
#include <cassert>
#include <cstring>
int main() {
    setup();
    loop(); assert(r2s::Client<std_srvs::srv::Trigger>::calls_ == 0);
    online = true; clock_ms = 100; loop();
    assert(r2s::Client<std_srvs::srv::Trigger>::calls_ == 0);
    clock_ms = 5000; loop();
    assert(r2s::Client<std_srvs::srv::Trigger>::calls_ == 1);
    clock_ms = 6000; loop();
    assert(r2s::Client<std_srvs::srv::Trigger>::calls_ == 1);
    r2s::Client<std_srvs::srv::Trigger>::scripted_ok_ = false;
    clock_ms = 10000; loop();
    assert(r2s::Client<std_srvs::srv::Trigger>::calls_ == 2);
    online = false; clock_ms = 20000; loop();
    assert(r2s::Client<std_srvs::srv::Trigger>::calls_ == 2);
    std_srvs::srv::Trigger::Request req{};
    std_srvs::srv::Trigger::Response res{};
    r2s::Service<std_srvs::srv::Trigger>::invoke_(req, res);
    assert(res.success == 1);
    assert(strcmp(res.message, "ok") == 0);
    reg_error = true; online = true; unsigned before = spins; loop();
    assert(spins == before);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_service/arduino_service.ino', body)


def test_action_paces_feedback_and_holds_it_off_the_link(tmp_path):
    """Feedback leaves at ten hertz to a live goal; the result still ends it."""
    body = r"""
#include <cassert>
typedef tf2_msgs::action::LookupTransform T;
int main() {
    setup();
    online = true; clock_ms = 10000; loop();
    assert(feedback_count == 0 && succeed_count == 0);
    T::Goal rejected{};
    rejected.target_frame[0] = '\0';
    assert(r2s::action::Server<T>::goal_cb_(rejected)
        == r2s::action::GoalResponse::REJECT);
    T::Goal goal{};
    goal.target_frame[0] = 'o';
    assert(r2s::action::Server<T>::goal_cb_(goal)
        == r2s::action::GoalResponse::ACCEPT_AND_EXECUTE);
    r2s::action::ServerGoalHandle<T> handle;
    r2s::action::Server<T>::accept_cb_(handle);
    goal_active = true;
    loop();
    assert(feedback_count == 1 && succeed_count == 0);
    loop();
    assert(feedback_count == 1 && succeed_count == 0);
    assert(feedback_attempts_ == 1);
    clock_ms = 10100; loop();
    assert(feedback_count == 2 && succeed_count == 0);
    clock_ms = 10200; loop();
    assert(feedback_count == 3 && succeed_count == 1);
    assert(feedback_attempts_ == 3);
    const T::Result &result = r2s::action::ServerGoalHandle<T>::last_result();
    assert(result.transform.transform.translation.x == 1.0);
    assert(result.transform.transform.translation.y == 2.0);
    assert(result.transform.transform.translation.z == 3.0);
    assert(result.transform.transform.rotation.w == 1.0);
    r2s::action::Server<T>::accept_cb_(handle);
    goal_canceling = false;
    online = false; clock_ms = 20000; loop(); loop();
    assert(feedback_count == 3 && succeed_count == 1);
    assert(feedback_attempts_ == 3);
    r2s::action::Server<T>::lost_cb_(handle);
    online = true; loop();
    assert(feedback_count == 3 && succeed_count == 1);
    r2s::action::Server<T>::accept_cb_(handle);
    goal_canceling = true;
    clock_ms = 21000; loop();
    assert(cancel_count == 1 && succeed_count == 1);
    r2s::action::Server<T>::accept_cb_(handle);
    goal_active = false;
    goal_canceling = false;
    clock_ms = 22000; loop();
    assert(feedback_count == 3 && succeed_count == 1);
    assert(feedback_attempts_ == 3);
    reg_error = true; unsigned before = spins; loop();
    assert(spins == before);
}
"""
    _drive_sketch(tmp_path, 'examples/arduino_action/arduino_action.ino', body)
