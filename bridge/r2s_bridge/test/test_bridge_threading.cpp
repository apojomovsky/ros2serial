// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The bridge under a multi-threaded executor: every entity shares one
// mutually exclusive callback group, and bidirectional traffic stays
// intact while four executor threads move it.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <pty.h>
#include <sys/select.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include "frame_helpers.hpp"
#include "slot_guard.hpp"
#include "r2s_bridge/bridge.hpp"
#include "rosidl_runtime_c/type_hash.h"

namespace r2s_bridge
{
namespace test
{
namespace
{

// A pty pair the bridge opens as its port: the test writes MCU bytes to the
// master side and reads the bridge's bytes back from it.
class Pty
{
public:
  Pty()
  {
    if (openpty(&master_, &slave_, nullptr, nullptr, nullptr) != 0) {
      throw std::runtime_error(std::string("openpty failed: ") + std::strerror(errno));
    }
    char name[64];
    if (ptsname_r(master_, name, sizeof name) != 0) {
      throw std::runtime_error(std::string("ptsname_r failed: ") + std::strerror(errno));
    }
    path_ = name;
    ::close(slave_);
    slave_ = -1;
  }
  ~Pty()
  {
    if (master_ >= 0) {
      ::close(master_);
    }
  }
  Pty(const Pty &) = delete;
  Pty & operator=(const Pty &) = delete;

  const std::string & path() const
  {
    return path_;
  }
  int master() const
  {
    return master_;
  }

private:
  int master_ = -1;
  int slave_ = -1;
  std::string path_;
};

std::array<std::uint8_t, 8> installed_hash(const std::string & type)
{
  const auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
  const rosidl_message_type_support_t *handle =
    rclcpp::get_message_typesupport_handle(type, "rosidl_typesupport_cpp", *library);
  const rosidl_type_hash_t *hash = handle->get_type_hash_func(handle);
  std::array<std::uint8_t, 8> out{};
  std::copy(hash->value, hash->value + 8u, out.begin());
  return out;
}

// One decoded frame back to bytes with its CRC checked.
std::vector<std::uint8_t> checked_decode(const std::vector<std::uint8_t> & unit)
{
  const std::vector<std::uint8_t> decoded = helper_decode_unit(unit);
  EXPECT_FALSE(decoded.empty()) << "the capture is not rCOBS";
  if (decoded.size() < 4u) {
    return {};
  }
  const std::uint16_t check = static_cast<std::uint16_t>(r2s_crc16_update_buf(
      R2S_CRC16_INIT, decoded.data(), static_cast<std::uint16_t>(decoded.size() - 2u)));
  EXPECT_EQ(static_cast<std::uint8_t>(check & 0xFFu), decoded[decoded.size() - 2u]);
  EXPECT_EQ(static_cast<std::uint8_t>(check >> 8u), decoded[decoded.size() - 1u]);
  return decoded;
}

class BridgeThreading : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  // The table is process-global: the guard fails the test that leaks a
  // slot instead of a later one.
  SlotLeakGuard leak_guard_;
};

TEST_F(BridgeThreading, SharesOneMutuallyExclusiveCallbackGroup)
{
  Pty pty;
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("port", pty.path())});
  auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
  const auto base = bridge->get_node_base_interface();
  std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
  base->for_each_callback_group(
    [&groups](rclcpp::CallbackGroup::SharedPtr group) {groups.push_back(group);});
  ASSERT_EQ(groups.size(), 1u)
    << "the link and kick waitables, the timer and the routes share one group";
  EXPECT_EQ(groups.front(), base->get_default_callback_group());
  EXPECT_EQ(groups.front()->type(), rclcpp::CallbackGroupType::MutuallyExclusive);
}

// A scripted MCU on the master side: answers the topic walk, then trades
// user frames both ways. The bridge runs on a 4-thread executor while a
// second node publishes and subscribes beside it.
class ScriptedMcu
{
public:
  explicit ScriptedMcu(int master)
  : master_(master) {}

  void write_frame(std::uint8_t topic, std::uint8_t seq, const std::vector<std::uint8_t> & payload)
  {
    std::vector<std::uint8_t> decoded{topic, seq};
    decoded.insert(decoded.end(), payload.begin(), payload.end());
    std::vector<std::uint8_t> wire = helper_wire_of(helper_with_check(decoded));
    std::size_t offset = 0;
    while (offset < wire.size()) {
      const ssize_t done = ::write(master_, wire.data() + offset, wire.size() - offset);
      if (done <= 0) {
        throw std::runtime_error(std::string("pty write failed: ") + std::strerror(errno));
      }
      offset += static_cast<std::size_t>(done);
    }
  }

  // Reads one decoded bridge frame, waiting up to the deadline.
  bool read_frame(
    std::vector<std::uint8_t> & decoded,
    std::chrono::steady_clock::time_point deadline)
  {
    while (std::chrono::steady_clock::now() < deadline) {
      fd_set set;
      FD_ZERO(&set);
      FD_SET(master_, &set);
      struct timeval timeout{0, 50000};
      const int ready = ::select(master_ + 1, &set, nullptr, nullptr, &timeout);
      if (ready < 0) {
        throw std::runtime_error(std::string("pty select failed: ") + std::strerror(errno));
      }
      if (ready == 0) {
        continue;
      }
      std::uint8_t chunk[512];
      const ssize_t done = ::read(master_, chunk, sizeof chunk);
      if (done <= 0) {
        continue;
      }
      pending_.insert(pending_.end(), chunk, chunk + done);
      for (const std::vector<std::uint8_t> & unit : helper_units_of(pending_)) {
        pending_.erase(pending_.begin(), pending_.begin() + unit.size());
        decoded = checked_decode(unit);
        if (!decoded.empty()) {
          return true;
        }
      }
    }
    return false;
  }

private:
  int master_;
  std::vector<std::uint8_t> pending_;
};

// The handshake the bridge walks for one Float32 publisher and one Twist
// subscription: HELLO, then one TOPIC answer per request, until READY.
void run_handshake(ScriptedMcu & mcu)
{
  const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
  const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
  mcu.write_frame(0x00u, 0u, helper_hello(7u, 2u));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  std::vector<std::uint8_t> frame;
  bool ready = false;
  while (!ready && mcu.read_frame(frame, deadline)) {
    if (frame.size() >= 4u && frame[0] == 0x00u && frame[2] == 0x03u) {
      const std::uint8_t index = frame[3];
      if (index == 0u) {
        mcu.write_frame(
          0x00u, 1u, helper_topic(0u, 16u, 0x00u, float_hash.data(),
            "std_msgs/msg/Float32", "battery"));
      } else if (index == 1u) {
        mcu.write_frame(
          0x00u, 2u, helper_topic(1u, 17u, 0x01u, twist_hash.data(),
            "geometry_msgs/msg/Twist", "cmd_vel"));
      }
    } else if (frame.size() >= 3u && frame[0] == 0x00u && frame[2] == 0x06u) {
      ready = true;
    }
  }
  ASSERT_TRUE(ready) << "the bridge completes the walk with READY";
}

// Four executor threads move the link while traffic flows both ways for
// five seconds: the MCU publishes Float32, a second node publishes Twist,
// and every frame arrives intact.
TEST_F(BridgeThreading, BidirectionalTrafficUnderMultiThreadedExecutor)
{
  Pty pty;
  ASSERT_EQ(::fcntl(pty.master(), F_SETFL, O_NONBLOCK), 0) << "the MCU reads never block";
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("port", pty.path())});
  auto bridge = std::make_shared<r2s_bridge::Bridge>(options);

  auto peer = std::make_shared<rclcpp::Node>("mt_peer");
  std::mutex received_mutex;
  std::vector<float> battery;
  const rclcpp::QoS best_effort = rclcpp::QoS(10).best_effort();
  auto sub = peer->create_subscription<std_msgs::msg::Float32>(
    "battery", best_effort,
    [&](std_msgs::msg::Float32 msg) {
      const std::lock_guard<std::mutex> guard(received_mutex);
      battery.push_back(msg.data);
    });
  auto pub = peer->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", best_effort);
  auto timer = peer->create_wall_timer(
    std::chrono::milliseconds(50), [&pub]() {
      geometry_msgs::msg::Twist command;
      command.linear.x = 1.25;
      command.angular.z = -0.5;
      pub->publish(command);
    });

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(bridge);
  executor.add_node(peer);
  std::thread spinner([&executor]() {executor.spin();});

  ScriptedMcu mcu(pty.master());
  run_handshake(mcu);
  const auto traffic_until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  std::uint8_t mcu_seq = 0;
  std::size_t cmd_vel_frames = 0;
  bool cmd_vel_seq_ok = true;
  bool cmd_vel_payload_ok = true;
  std::uint8_t cmd_vel_seq = 0;
  bool cmd_vel_first = true;
  std::vector<std::uint8_t> cmd_vel_payload;
  std::vector<std::uint8_t> frame;
  auto next_mcu_send = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() < traffic_until) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_mcu_send) {
      next_mcu_send = now + std::chrono::milliseconds(50);
      mcu.write_frame(16u, mcu_seq++, {0x00u, 0x00u, 0xC0u, 0x3Fu});
    }
    if (mcu.read_frame(frame, now + std::chrono::milliseconds(50))) {
      if (frame.size() > 4u && frame[0] == 17u) {
        ++cmd_vel_frames;
        const std::vector<std::uint8_t> payload(frame.begin() + 2, frame.end() - 2);
        if (payload.size() != 48u) {
          cmd_vel_payload_ok = false;
        } else if (cmd_vel_first) {
          cmd_vel_payload = payload;
          cmd_vel_seq = frame[1];
          cmd_vel_first = false;
        } else {
          const std::uint8_t expect = static_cast<std::uint8_t>(cmd_vel_seq + 1u);
          cmd_vel_seq_ok = cmd_vel_seq_ok && (frame[1] == expect);
          cmd_vel_seq = frame[1];
          cmd_vel_payload_ok = cmd_vel_payload_ok && (payload == cmd_vel_payload);
        }
      }
    }
  }
  executor.cancel();
  spinner.join();

  // The routes the handshake created join the same group: the bridge
  // still owns exactly one mutually exclusive group with traffic flowing.
  const auto base = bridge->get_node_base_interface();
  std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
  base->for_each_callback_group(
    [&groups](rclcpp::CallbackGroup::SharedPtr group) {groups.push_back(group);});
  ASSERT_EQ(groups.size(), 1u) << "the routes join the one shared group";
  EXPECT_EQ(groups.front(), base->get_default_callback_group());

  std::vector<float> snapshot;
  {
    const std::lock_guard<std::mutex> guard(received_mutex);
    snapshot = battery;
  }
  EXPECT_GE(snapshot.size(), 50u) << "the MCU flow reaches the ROS graph";
  for (const float value : snapshot) {
    EXPECT_FLOAT_EQ(value, 1.5F);
  }
  EXPECT_GE(cmd_vel_frames, 50u) << "the ROS flow reaches the MCU";
  EXPECT_TRUE(cmd_vel_payload_ok) << "every Twist packs to the same 48 bytes";
  EXPECT_TRUE(cmd_vel_seq_ok) << "the host-to-MCU seq never skips";
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge
