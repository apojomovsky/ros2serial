// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors
// The topic family behind the router: remapping, QoS depth, paced
// host-to-MCU traffic and converted payloads both ways, through a real
// node with a scripted link and real type support.
#include "router_fixture.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

TEST_F(RouterNode, RemappingAppliesToTheMcuTopics)
{
    RouterFixture fixture("remap", remapped(), RouterParams{});
    fixture.handshake();
    const std::map<std::string, std::string> topics = topic_map(fixture.node());
    EXPECT_EQ(topics.count("/robot1/power/battery"), 1u) << "the launch remapping renames battery";
    auto cmd_vel = topics.find("/robot1/cmd_vel");
    ASSERT_NE(cmd_vel, topics.end());
    EXPECT_EQ(cmd_vel->second, "geometry_msgs/msg/Twist");
}

TEST_F(RouterNode, QosDepthSetsHistoryDepth)
{
    RouterParams params;
    params.qos_depth = 7;
    RouterFixture fixture("qos", remapped(), params);
    fixture.handshake(0x09u);
    const std::optional<rclcpp::QoS> pub_qos = fixture.router().endpoint_qos(kBattery);
    ASSERT_TRUE(pub_qos.has_value());
    EXPECT_EQ(pub_qos->history(), rclcpp::HistoryPolicy::KeepLast);
    EXPECT_EQ(pub_qos->depth(), 7u);
    EXPECT_EQ(pub_qos->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
    const std::optional<rclcpp::QoS> sub_qos = fixture.router().endpoint_qos(kCmdVel);
    ASSERT_TRUE(sub_qos.has_value());
    EXPECT_EQ(sub_qos->history(), rclcpp::HistoryPolicy::KeepLast);
    EXPECT_EQ(sub_qos->depth(), 7u) << "the reliable flag selects reliable delivery";
    EXPECT_EQ(sub_qos->reliability(), rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_FALSE(fixture.router().endpoint_qos(18u).has_value()) << "no such topic is routed";
}

TEST(QosOverrides, ParsesReliableBestEffortAndTransientLocal)
{
    const auto parsed = parse_qos_overrides(
    {"battery=reliable", "cmd_vel=best_effort,transient_local", "echo=reliable,transient_local"});
    ASSERT_EQ(parsed.size(), 3u);
    EXPECT_TRUE(parsed.at("battery").reliable);
    EXPECT_FALSE(parsed.at("battery").transient_local);
    EXPECT_FALSE(parsed.at("cmd_vel").reliable);
    EXPECT_TRUE(parsed.at("cmd_vel").transient_local);
    EXPECT_TRUE(parsed.at("echo").reliable);
    EXPECT_TRUE(parsed.at("echo").transient_local);
}

TEST(QosOverrides, MalformedEntriesThrowNamingTheEntry)
{
    for (const std::string & entry :
    {"battery", "=reliable", "battery=", "battery=bogus", "battery=reliable,latched",
      "battery=reliable,", "battery=transient_local", "battery=reliable,reliable",
        "battery=reliable,transient_local,transient_local"}) {
    try {
      parse_qos_overrides({entry});
      FAIL() << "entry should throw: " << entry;
    } catch (const std::invalid_argument & error) {
      EXPECT_NE(std::string(error.what()).find(entry), std::string::npos) << entry;
    }
    }
}

TEST(QosOverrides, DuplicateTopicThrowsNamingTheEntry)
{
    try {
    parse_qos_overrides({"battery=reliable", "battery=best_effort"});
    FAIL() << "a duplicate topic should throw";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("battery=best_effort"), std::string::npos);
    }
}

TEST_F(RouterNode, QosOverrideSetsPublisherReliabilitySes31)
{
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"battery=reliable"});
    RouterFixture fixture("qos_pub_override", remapped(), params);
    fixture.handshake();
    const std::optional<rclcpp::QoS> qos = fixture.router().endpoint_qos(kBattery);
    ASSERT_TRUE(qos.has_value());
    EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_EQ(qos->durability(), rclcpp::DurabilityPolicy::Volatile);
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u);
    EXPECT_TRUE(logged_has(fixture.logged(), "battery"));
    EXPECT_TRUE(logged_has(fixture.logged(), "reliable"));
    for (const auto & topic : fixture.router().diagnostics().topics) {
    if (topic.topic_name == "battery") {
      EXPECT_EQ(topic.reliability, "reliable");
      EXPECT_EQ(topic.durability, "volatile");
    }
    }
}

TEST_F(RouterNode, QosOverrideSetsSubscriptionReliabilityAndDurabilitySes31)
{
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"cmd_vel=best_effort,transient_local"});
    RouterFixture fixture("qos_sub_override", remapped(), params);
    fixture.handshake(0x09u);
    const std::optional<rclcpp::QoS> qos = fixture.router().endpoint_qos(kCmdVel);
    ASSERT_TRUE(qos.has_value());
    EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
    EXPECT_EQ(qos->durability(), rclcpp::DurabilityPolicy::TransientLocal);
    const auto snapshot = fixture.router().diagnostics();
    bool found = false;
    for (const auto & topic : snapshot.topics) {
    if (topic.topic_name == "cmd_vel") {
      found = true;
      EXPECT_EQ(topic.reliability, "best_effort");
      EXPECT_EQ(topic.durability, "transient_local");
    }
    if (topic.topic_name == "battery") {
      EXPECT_EQ(topic.reliability, "best_effort");
      EXPECT_EQ(topic.durability, "volatile");
    }
    }
    EXPECT_TRUE(found);
}

TEST_F(RouterNode, IncompatibleQosWarningNamesTopicAndFix)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn", remapped(), RouterParams{});
    fixture.handshake();
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [](const std_msgs::msg::Float32 &) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "incompatible") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    ASSERT_TRUE(logged_has(fixture.logged(), "incompatible"));
    EXPECT_TRUE(logged_has(fixture.logged(), "battery"));
    EXPECT_TRUE(logged_has(fixture.logged(), "best_effort"));
    EXPECT_TRUE(logged_has(fixture.logged(), "reliable"));
    EXPECT_TRUE(logged_has(fixture.logged(), "qos.overrides"));
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=reliable"));
    for (int i = 0; i < 20; ++i) {
    spin_node(fixture.node());
    }
    int warnings = 0;
    for (const std::string & line : fixture.logged()) {
    if (line.find("incompatible") != std::string::npos) {
      ++warnings;
    }
    }
    EXPECT_EQ(warnings, 1) << "the warning fires once per topic and remote pair";
}

TEST_F(RouterNode, IncompatibleQosWarningOnSubscriptionRoute)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn_sub", remapped(), RouterParams{});
    fixture.handshake(0x09u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).best_effort());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "cmd_vel=best_effort") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "incompatible"));
    EXPECT_TRUE(logged_has(fixture.logged(), "cmd_vel=best_effort"));
}

TEST_F(RouterNode, IncompatibleWarningsFireForBothRouteDirections)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn_both", remapped(), RouterParams{});
    fixture.handshake(0x09u);
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [](const std_msgs::msg::Float32 &) {});
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).best_effort());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (
    !(logged_has(fixture.logged(), "battery=reliable") &&
    logged_has(fixture.logged(), "cmd_vel=best_effort")) &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=reliable"))
      << "the publisher route warns";
    EXPECT_TRUE(logged_has(fixture.logged(), "cmd_vel=best_effort"))
      << "the subscription route warns with the same count and policy";
    int warnings = 0;
    for (const std::string & line : fixture.logged()) {
    if (line.find("incompatible QoS:") != std::string::npos) {
      ++warnings;
    }
    }
    EXPECT_GE(warnings, 2);
}

TEST_F(RouterNode, IncompatibleDurabilityWarningSuggestsTransientLocal)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn_dur", remapped(), RouterParams{});
    fixture.handshake();
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort().transient_local(),
    [](const std_msgs::msg::Float32 &) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "battery=best_effort,transient_local") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "incompatible QoS durability"));
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=best_effort,transient_local"));
}

TEST_F(RouterNode, IncompatibleWarningWithOverrideSet)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"battery=best_effort"});
    RouterFixture fixture("qos_warn_override", remapped(), params);
    fixture.handshake();
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [](const std_msgs::msg::Float32 &) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "battery=reliable") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=reliable"));
}

TEST_F(RouterNode, IncompatibleSubscriptionDurabilityWarning)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"cmd_vel=best_effort,transient_local"});
    RouterFixture fixture("qos_warn_sub_dur", remapped(), params);
    fixture.handshake(0x09u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).best_effort());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "'cmd_vel=best_effort'") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "incompatible QoS durability"));
    EXPECT_TRUE(logged_has(fixture.logged(), "'cmd_vel=best_effort'"));
}

TEST_F(RouterNode, McuToHostForwardsTheConvertedMessage)
{
    RouterFixture fixture("up", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
  // The bridge publishes best effort on this topic ([SES-31]), so the
  // probe subscribes best effort too; a reliable probe would never match.
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u);
    EXPECT_FLOAT_EQ(received[0], 1.5F);
}

TEST_F(RouterNode, HostToMcuSendsThePackedMessage)
{
    RouterFixture fixture("down", remapped(), RouterParams{});
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = 1.0;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
    ASSERT_GE(decoded.size(), 4u);
    EXPECT_EQ(decoded[0], kCmdVel);
    EXPECT_EQ(decoded[1], 0u) << "the first frame on a topic carries seq 0";
    std::vector<std::uint8_t> want{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F};
    want.resize(48u, 0x00u);
    EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 2u, decoded.end() - 2u), want);
}

// While the session is not CONNECTED, host-to-MCU frames never reach the
// wire: every queued payload is dropped and counted per topic ([SES-36]).
// covers: SES-36
TEST_F(RouterNode, HostToMcuFramesAreDroppedWhileNotConnected)
{
    RouterFixture fixture("drop_nc", remapped(), RouterParams{});
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    const auto publish_one = [&]() {
      geometry_msgs::msg::Twist twist;
      twist.linear.x = 1.0;
      pub->publish(twist);
      spin_node(fixture.node());
    };
    const auto user_frames = [&](const std::vector<std::vector<std::uint8_t>> & units) {
      std::size_t count = 0;
      for (const auto & unit : units) {
        const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
        if (!decoded.empty() && decoded[0] == kCmdVel) {
          ++count;
        }
      }
      return count;
    };
    const auto finish_walk = [&]() {
      const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
      fixture.deliver_frame(
              kHelperControl, 1u,
              helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
              "battery"));
      fixture.expect_topic_req(1u);
      const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
      fixture.deliver_frame(
              kHelperControl, 2u,
              helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
              "cmd_vel"));
      fixture.drain();
    };
    const auto finish_handshake = [&](std::uint32_t token) {
      fixture.deliver_frame(kHelperControl, 0u, helper_hello(token, 2u));
      fixture.advance_past_boot_wait();
      fixture.expect_topic_req(0u);
      finish_walk();
    };
    // HANDSHAKING: a frame queued before the reset and one published during
    // the walk both drain without a send.
    publish_one();
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(8u, 2u));
    fixture.advance_past_boot_wait();
    ASSERT_EQ(fixture.router().diagnostics().link_state, "handshaking");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "no user frame goes out while handshaking";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 1u);
    EXPECT_EQ(fixture.router().dropped(kCmdVel), 0u) << "the pacer count stays separate";
    publish_one();
    fixture.advance(1u);
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "a publish during the walk drains too";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 2u);
    // The walk still completes: no HELLO the dropped frames would have
    // provoked restarts it.
    finish_walk();
    EXPECT_EQ(fixture.router().diagnostics().link_state, "connected");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "nothing queued before READY leaks out after it";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 2u);
    EXPECT_EQ(fixture.router().diagnostics().topics.size(), 2u);
    // BOOT_WAIT: the port drops, the reconnect reopens it, and a publish in
    // the wait drains the same way.
    publish_one();
    fixture.script_closed();
    fixture.router().poll();
    ASSERT_EQ(fixture.router().diagnostics().link_state, "disconnected");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "no user frame goes out on the way down";
    fixture.reopen_link();
    fixture.advance(1500u);
    ASSERT_EQ(fixture.router().diagnostics().link_state, "boot_wait");
    publish_one();
    fixture.advance(1u);
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "no user frame goes out while boot waiting";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 4u);
    finish_handshake(9u);
    EXPECT_EQ(fixture.router().diagnostics().link_state, "connected");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "nothing queued before READY leaks out after it";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 4u);
}

// A ROS message on an idle link must reach the wire without waiting for
// the timer: the subscription hands the pacer the message and kicks the
// transmit path, so the frame leaves on the kick instead of the next pass.
TEST_F(RouterNode, TransmitServesRosArrivalsWithNoTimerPass)
{
  RouterFixture fixture("kick", remapped(), RouterParams{});
  fixture.handshake();
  KickHarness harness(fixture);
  auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 1.0;
  pub->publish(twist);
  ASSERT_TRUE(spin_until_kicked(fixture, harness))
      << "the subscription must kick the transmit path";
  fire_kick(harness);
  const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
  ASSERT_GE(decoded.size(), 4u);
  EXPECT_EQ(decoded[0], kCmdVel);
  EXPECT_EQ(decoded[1], 0u) << "the first frame on a topic carries seq 0";
}

// The generic subscription hands the router a const serialized message,
// the only callback form a newer rclcpp accepts without a deprecation: a
// CDR message published raw from a const pointer must still reach the wire.
TEST_F(RouterNode, RoutesAConstSerializedMessageToTheWire)
{
  RouterFixture fixture("const_cdr", remapped(), RouterParams{});
  fixture.handshake();
  KickHarness harness(fixture);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 1.0;
  auto cdr = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<geometry_msgs::msg::Twist>().serialize_message(&twist, cdr.get());
  const std::shared_ptr<const rclcpp::SerializedMessage> message = cdr;
  auto pub = fixture.node()->create_generic_publisher(
    "cmd_vel", "geometry_msgs/msg/Twist", rclcpp::QoS(10));
  pub->publish(*message);
  ASSERT_TRUE(spin_until_kicked(fixture, harness))
      << "the const serialized message must reach the router";
  fire_kick(harness);
  const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
  ASSERT_GE(decoded.size(), 4u);
  EXPECT_EQ(decoded[0], kCmdVel);
  EXPECT_EQ(decoded[1], 0u) << "the first frame on a topic carries seq 0";
}

// The readiness wakeup enters here, not through poll(): the bytes must reach
// their publisher with no timer pass, or every arrival would wait for one.
TEST_F(RouterNode, ReceiveForwardsArrivalsWithNoTimerPass)
{
    RouterFixture fixture("wake", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.script_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    ASSERT_TRUE(fixture.router().receive()) << "the arrival is work the callback must do";
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u);
    EXPECT_FLOAT_EQ(received[0], 1.5F);
    EXPECT_FALSE(fixture.router().receive()) << "a drained link reports nothing to do";
}

// A quiet link costs one read: the executor must be able to sleep again
// instead of running the receive path until the timer returns.
TEST_F(RouterNode, ReceiveReportsNothingOnAQuietLink)
{
    RouterFixture fixture("quiet", remapped(), RouterParams{});
    fixture.handshake();
    EXPECT_FALSE(fixture.router().receive());
}

TEST_F(RouterNode, BadPayloadLogsTheTopicAndField)
{
    RouterFixture fixture("bad", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a truncated payload is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "battery")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "data")) << "the drop names the field path";
}

TEST_F(RouterNode, TrailingBytesLogged)
{
    RouterFixture fixture("trail", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F, 0xFF});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a payload with trailing bytes is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "battery")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "#255")) << "the drop names the unknown field";
}

TEST_F(RouterNode, BadVarintLogged)
{
    RouterFixture fixture("varint", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true);
    std::vector<std::string> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::String>(
        "log_text", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::String & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(RouterFixture::kLogText, 0u, {0x80, 0x00});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a malformed length is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
}

TEST_F(RouterNode, NulInStringLoggedWithFieldPath)
{
    RouterFixture fixture("nul", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true);
    std::vector<std::string> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::String>(
        "log_text", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::String & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(RouterFixture::kLogText, 0u, {0x03, 0x61, 0x00, 0x62});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a string with NUL is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "data")) << "the drop names the field path";
}

TEST_F(RouterNode, OverlongRosStringDropped)
{
    RouterFixture fixture("long", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true, 0x01u);
    auto pub = fixture.node()->create_publisher<std_msgs::msg::String>("log_text", 10);
    std_msgs::msg::String text;
    text.data = std::string(70000, 'x');
    pub->publish(text);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(fixture.drain().empty()) << "an overlong string never goes out";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, BadNameTopicGetsNoRoute)
{
    RouterFixture fixture("badname", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
          "not a topic name"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kCmdVel && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an invalid name gets TOPIC_STATUS 3 before any endpoint exists";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "an invalid name gets no route";
    EXPECT_TRUE(logged_has(fixture.logged(), "not a topic name")) << "the refusal names the topic";
}

TEST_F(RouterNode, UnknownTypeTopicGetsNoRoute)
{
    RouterFixture fixture("unknowntype", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> zero{};
    fixture.deliver_frame(kHelperControl, 2u,
                          helper_topic(1u, kCmdVel, 0x01u, zero.data(), "nope/msg/Nope", "nope"));
    fixture.drain();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "an unknown type gets no route";
    EXPECT_TRUE(logged_has(fixture.logged(), "nope")) << "the refusal names the topic";
}

// covers: CTL-13
TEST_F(RouterNode, DuplicateIdMixedDirectionsKeepsTheFirstRoute)
{
    RouterFixture fixture("dupid", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kBattery, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "the repeated id answers TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u)
      << "the repeated id gets no second route";
    EXPECT_EQ(fixture.router().diagnostics().endpoint_creations, 1u)
      << "one route made, so the scheduler holds one entry";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice")) << "the refusal names the repeat";
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u) << "the first route still decodes its own type";
    EXPECT_FLOAT_EQ(received[0], 1.5F);
}

// covers: CTL-13, SES-40
TEST_F(RouterNode, AbsoluteTopicNamesAreRefused)
{
    RouterFixture fixture("abstopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    // No drain between the two declares: each expect_topic_req drains the
    // STATUS the previous declare answered, so one drain at the end sees
    // both verdicts.
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "/abs1"));
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "/abs2"));
    bool refused_pub = false;
    bool refused_sub = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        if (decoded[3] == kBattery && decoded[4] == 0x03u) {
          refused_pub = true;
        }
        if (decoded[3] == kCmdVel && decoded[4] == 0x03u) {
          refused_sub = true;
        }
      }
    }
    EXPECT_TRUE(refused_pub) << "an absolute publisher gets TOPIC_STATUS 3";
    EXPECT_TRUE(refused_sub) << "an absolute subscription gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "announce a relative name"));
    EXPECT_TRUE(logged_has(fixture.logged(), "remapping"));
}

// covers: CTL-13, SES-40
TEST_F(RouterNode, EmptyTopicNameIsRefused)
{
    RouterFixture fixture("emptytopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 1u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", ""));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an empty name gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "announce a relative name"));
}

// covers: CTL-13, SES-40
TEST_F(RouterNode, TildeTopicNameStaysAllowed)
{
    RouterFixture fixture("tildetopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "~/nv"));
    fixture.drain();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u);
    EXPECT_EQ(topic_map(fixture.node()).count("/robot1/tildetopic/nv"), 1u)
      << "a tilde name resolves under the node's namespace";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, RepeatedSlashTopicNameIsRefused)
{
    RouterFixture fixture("slashname", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    // The answered TOPIC leaves its STATUS next to the following REQ, so the
    // valid name's ok verdict is read here, not in the final drain.
    bool kept = false;
    for (const auto & unit : fixture.expect_topic_req(1u)) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x00u)
      {
        kept = true;
      }
    }
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "a//b"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        if (decoded[3] == kCmdVel && decoded[4] == 0x03u) {
          refused = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the valid name still gets TOPIC_STATUS 0";
    EXPECT_TRUE(refused) << "a name with an empty segment gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "an invalid name gets no route";
    EXPECT_TRUE(logged_has(fixture.logged(), "invalid")) << "the refusal names the reason";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, SubstitutionTopicNameIsRefused)
{
    RouterFixture fixture("substname", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 1u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "a{b}c"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an unexpandable name gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "invalid")) << "the refusal names the reason";
}

// covers: CTL-13, SES-51
TEST_F(RouterNode, RelativeAndAbsoluteSpellingsConflict)
{
    RouterFixture fixture("absrel", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "/robot1/x"));
    // The answered TOPIC leaves its STATUS next to the following REQ, so the
    // absolute name's refusal is read here, not in the final drain.
    bool absolute_refused = false;
    for (const auto & unit : fixture.expect_topic_req(1u)) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        absolute_refused = true;
      }
    }
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "x"));
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[4] == 0x03u)
      {
        if (decoded[3] == kCmdVel) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(absolute_refused) << "an absolute name gets TOPIC_STATUS 3";
    EXPECT_TRUE(conflict) << "the relative spelling of the same ROS name gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: CTL-13, SES-51
TEST_F(RouterNode, RemapFoldConflicts)
{
    RouterFixture fixture("remapfold", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    // The answered TOPIC leaves its STATUS next to the following REQ, so the
    // remapped name's ok verdict is read here, not in the final drain.
    bool kept = false;
    for (const auto & unit : fixture.expect_topic_req(1u)) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x00u)
      {
        kept = true;
      }
    }
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32",
          "power/battery"));
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        if (decoded[3] == kCmdVel && decoded[4] == 0x03u) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the remapped name still gets TOPIC_STATUS 0";
    EXPECT_TRUE(conflict) << "the name it remaps onto gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "the fold gets no second route";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, HandshakeWithoutNodeServicesKeepsRawNames)
{
    RouterFixture fixture("nonodesvc", remapped(), RouterParams{}, 512u, true, SessionConfig(),
      true, false);
    fixture.handshake();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u)
      << "without node interfaces the announced names still route";
}

// covers: CTL-13, SES-41
TEST_F(RouterNode, DenylistedTopicNameIsRefused)
{
    RouterFixture fixture("denytopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "rosout"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kCmdVel && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "a denylisted topic gets TOPIC_STATUS 3";
    EXPECT_EQ(topic_map(fixture.node()).count("/robot1/rosout"), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "reserved"));
}

// covers: CTL-13, SES-42
TEST_F(RouterNode, AllowlistRefusesUnlistedTopics)
{
    RouterParams params;
    params.names_allow = {{"pub", "battery", "std_msgs/msg/Float32"}};
    RouterFixture fixture("allowtopic", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kCmdVel && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an unlisted topic gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u) << "a listed topic still routes";
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "names.allow"));
}

TEST_F(RouterNode, BadBoolLoggedWithFieldPath)
{
    RouterFixture fixture("badbool", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(9u, 1u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> bool_hash = installed_hash("std_msgs/msg/Bool");
    fixture.deliver_frame(kHelperControl, 1u,
                          helper_topic(0u, kBattery, 0x00u, bool_hash.data(), "std_msgs/msg/Bool",
          "flag"));
    fixture.drain();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    std::vector<bool> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Bool>(
        "flag", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Bool & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x02});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a bad bool byte is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "flag")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "data")) << "the drop names the field path";
}

TEST_F(RouterNode, FramesOutsideARouteAreIgnored)
{
    RouterFixture fixture("stray", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(20u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    fixture.deliver_frame(kCmdVel, 0u, {0x01});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "no route means no publication";
}

TEST_F(RouterNode, KeepLatestSubDropsTheOlderMessage)
{
    RouterFixture fixture("latest", remapped(), RouterParams{});
    fixture.handshake(0x05u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist first;
    first.linear.x = 1.0;
    pub->publish(first);
    spin_node(fixture.node());
    geometry_msgs::msg::Twist second;
    second.linear.x = 2.0;
    pub->publish(second);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(fixture.router().dropped(kCmdVel), 1u) << "the replaced message is counted";
    const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
    ASSERT_GE(decoded.size(), 12u);
    const std::vector<std::uint8_t> want{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40};
    EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 2u, decoded.begin() + 10u), want)
        << "only the newest message goes out";
}

TEST_F(RouterNode, OversizeRosMessageIsDropped)
{
    RouterFixture fixture("big", remapped(), RouterParams{}, 20u);
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(fixture.drain().empty()) << "a frame past max_frame never goes out";
    EXPECT_TRUE(logged_has(fixture.logged(), "cmd_vel")) << "the drop names the topic";
    EXPECT_EQ(fixture.router().dropped(kCmdVel), 0u) << "the pacer never saw it";
}

TEST_F(RouterNode, IdenticalRehandshakeKeepsRoutes)
{
    RouterFixture fixture("re", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.handshake(0x01u, 8u);
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u);
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u) << "traffic flows again after the re-handshake";
    EXPECT_FLOAT_EQ(received[0], 1.5F);
}

TEST_F(RouterNode, AlternatingTablesBoundEndpointCreations)
{
    SessionConfig storm;
    storm.max_resets_per_minute = 100000;
    RouterFixture fixture("alternating", remapped(), RouterParams{}, 512u, true, storm);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    const auto handshake_table = [&](bool second) {
        const std::string tag = second ? "b" : "a";
        fixture.deliver_frame(kHelperControl, 0u, helper_hello(0u, 2u));
        fixture.advance_past_boot_wait();
        fixture.expect_topic_req(0u);
        fixture.deliver_frame(
          kHelperControl, 1u,
          helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
            "battery_" + tag));
        fixture.expect_topic_req(1u);
        fixture.deliver_frame(
          kHelperControl, 2u,
          helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
            "cmd_vel_" + tag));
        fixture.drain();
      };
    handshake_table(false);
    EXPECT_EQ(fixture.router().diagnostics().endpoint_creations, 2u)
        << "the first handshake is exempt from the budget";
    for (int i = 0; i < 40; ++i) {
      handshake_table(i % 2 == 0);
    }
    const Router::Diagnostics bounded = fixture.router().diagnostics();
    EXPECT_LE(bounded.endpoint_creations, 62u)
        << "forty alternating re-handshakes stay within the per-minute budget";
    EXPECT_TRUE(
      std::any_of(bounded.topics.begin(), bounded.topics.end(),
        [](const Router::TopicDiagnostics & topic) {return topic.route_missing;}))
        << "the excess topics wait without a route";
    fixture.advance(61000u);
    handshake_table(false);
    const Router::Diagnostics healed = fixture.router().diagnostics();
    EXPECT_FALSE(
      std::any_of(healed.topics.begin(), healed.topics.end(),
        [](const Router::TopicDiagnostics & topic) {return topic.route_missing;}))
        << "the budget refills and the missing routes heal";
}

TEST_F(RouterNode, RateOverrideKeysOnTheAnnouncedName)
{
    RouterParams params;
    params.rate_limits["cmd_vel"] = 1.0;
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "cmd_vel:=steer/cmd_vel"});
    RouterFixture fixture("remaprate", options, params);
    fixture.handshake();
    EXPECT_EQ(topic_map(fixture.node()).count("/robot1/steer/cmd_vel"), 1u)
        << "the launch remapping renames the subscription";
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(fixture.drain().size(), 1u) << "the first frame goes out at once";
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(fixture.drain().empty()) << "the announced-name override paces the remapped topic";
    fixture.advance(1000u);
    const std::vector<std::vector<std::uint8_t>> last = fixture.drain();
    ASSERT_EQ(last.size(), 2u) << "the heartbeat and the paced frame";
    const std::vector<std::uint8_t> heartbeat = fixture.checked_decode(last[0]);
    ASSERT_GE(heartbeat.size(), 1u);
    EXPECT_EQ(heartbeat[0], 4u) << "the heartbeat goes out on its period";
    const std::vector<std::uint8_t> paced = fixture.checked_decode(last[1]);
    ASSERT_GE(paced.size(), 4u);
    EXPECT_EQ(paced[0], kCmdVel) << "the second frame follows its second";
}

TEST_F(RouterNode, RehandshakeRefreshesTheBurst)
{
    RouterParams params;
    params.tx_budget_pct = 10;
    RouterFixture fixture("burst", remapped(), params);
    fixture.handshake(0x01u, 7u, true, 0x01u, 512u);
    auto pub = fixture.node()->create_publisher<std_msgs::msg::String>("log_text", 10);
    std_msgs::msg::String text;
    text.data = std::string(1500, 'z');
    const auto log_frames = [&fixture]() {
      std::size_t count = 0;
      for (const auto & unit : fixture.drain()) {
        const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
        if (!decoded.empty() && decoded[0] == RouterFixture::kLogText) {
          ++count;
        }
      }
      return count;
    };
    pub->publish(text);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(log_frames(), 0u) << "a 1506 byte frame never fits a 512 byte max_frame";
    fixture.handshake(0x01u, 8u, true, 0x01u, 2048u);
    EXPECT_EQ(fixture.router().subscription_count(), 2u) << "the identical table keeps its routes";
    pub->publish(text);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(log_frames(), 0u) << "the 1152 byte budget cannot carry 1513 bytes yet";
    fixture.advance(1000u);
    EXPECT_EQ(log_frames(), 1u) << "the refreshed burst carries the frame";
}

TEST_F(RouterNode, MissingRouteIsRetriedOnLaterPolls)
{
    RouterFixture fixture("repair", remapped(), RouterParams{});
  // The first handshake is exempt from the creation budget, so the
  // back-to-back second table leaves its last topic without a route.
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    EXPECT_EQ(fixture.router().publisher_count(), 60u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
  // Later polls retry the missing route instead of losing it silently: it
  // waits while the budget is spent, then the refilled budget serves it.
    const auto count_named = [&fixture]() {
      return std::count_if(fixture.logged().begin(), fixture.logged().end(),
      [](const std::string & line) {
            return line.find("'fill60'") != std::string::npos;
          });
    };
    EXPECT_EQ(count_named(), 0u) << "the missing route has no endpoint yet";
    fixture.advance(999u);
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "the spent budget waits";
    fixture.advance(1000u);
    EXPECT_EQ(fixture.router().publisher_count(), 61u) << "the refilled budget heals the route";
    EXPECT_GE(count_named(), 1u) << "the repair serves the missing route";
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "fill0", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(16u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u) << "the healthy route keeps flowing";
}

TEST_F(RouterNode, TwoMissingRoutesAreRetried)
{
    RouterFixture fixture("repairtwo", remapped(), RouterParams{});
  // The back-to-back second table holds two topics past the budget, so
  // both wait without a route and both heal as the budget refills.
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 62);
    EXPECT_EQ(fixture.router().publisher_count(), 60u);
    const auto count_named = [&fixture](const std::string & name) {
      return std::count_if(
            fixture.logged().begin(), fixture.logged().end(),
        [&name](const std::string & line) {
          return line.find("'" + name + "'") != std::string::npos;
            });
    };
    EXPECT_EQ(count_named("fill60"), 0u) << "the first missing route has no endpoint yet";
    EXPECT_EQ(count_named("fill61"), 0u) << "the second missing route has no endpoint yet";
    fixture.advance(1500u);
    EXPECT_GE(count_named("fill60"), 1u) << "the first missing route is retried";
    EXPECT_EQ(count_named("fill61"), 0u) << "one refill serves one route";
    // The refill spans the link timeout, so a user frame keeps the session
    // connected while the second refill accrues.
    fixture.deliver_frame(16u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    fixture.advance(1000u);
    EXPECT_GE(count_named("fill61"), 1u) << "the next refill serves the second route";
    EXPECT_EQ(fixture.router().publisher_count(), 62u) << "both missing routes heal";
}

TEST_F(RouterNode, MissingRouteSurfacesInDiagnostics)
{
    RouterFixture fixture("diagmissing", remapped(), RouterParams{});
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    const Router::Diagnostics diagnostics = fixture.router().diagnostics();
    ASSERT_EQ(diagnostics.topics.size(), 61u);
    std::size_t missing = 0u;
    for (const auto & topic : diagnostics.topics) {
      if (topic.route_missing) {
        ++missing;
        EXPECT_FALSE(topic.route_error.empty()) << "the missing route names its reason";
      }
    }
    EXPECT_EQ(missing, 1u) << "the budgeted route reports missing";
}

TEST(RouterOverrides, ParsesTopicRates)
{
    const std::map<std::string, double> rates = parse_rate_overrides({"cmd_vel=20", "battery=0.5"});
    EXPECT_EQ(rates.size(), 2u);
    EXPECT_DOUBLE_EQ(rates.at("cmd_vel"), 20.0);
    EXPECT_DOUBLE_EQ(rates.at("battery"), 0.5);
}

TEST(RouterOverrides, MalformedEntriesThrowNamingTheEntry)
{
    for (const std::string & entry :
      {"bogus", "cmd_vel=-1", "again=1=2", "x==", "=5", "topic=", "fast=inf"})
    {
    SCOPED_TRACE(entry);
    try {
    parse_rate_overrides({entry});
    FAIL() << "a malformed entry opens no bridge";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find(entry), std::string::npos);
    }
    }
}

TEST(RouterOverrides, DuplicateTopicsThrowNamingTheEntry)
{
    try {
    parse_rate_overrides({"cmd_vel=20", "cmd_vel=30"});
    FAIL() << "a duplicate topic opens no bridge";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("cmd_vel=30"), std::string::npos);
    }
}

TEST_F(RouterNode, OverridesNamingNoAnnouncedTopicWarnOncePerHandshake)
{
    RouterParams params;
    params.rate_limits = {{"cmd_vel", 5.0}, {"ghost", 5.0}};
    params.qos_overrides = {{"battery", QosOverride{}}, {"phantom", QosOverride{}}};
    RouterFixture fixture("unused", remapped(), std::move(params));
    fixture.handshake();
    EXPECT_EQ(count_logged(fixture.logged(), "ghost"), 1u);
    EXPECT_EQ(count_logged(fixture.logged(), "phantom"), 1u);
    EXPECT_EQ(count_logged(fixture.logged(), "names no announced topic"), 2u);
    fixture.handshake(0x01u, 8u);
    EXPECT_EQ(count_logged(fixture.logged(), "ghost"), 2u);
    EXPECT_EQ(count_logged(fixture.logged(), "phantom"), 2u);
    EXPECT_EQ(count_logged(fixture.logged(), "names no announced topic"), 4u);
}

TEST_F(RouterNode, MalformedLengthPrefixIsABadVarint)
{
  // A string length past the 16-bit wire limit is malformed, never a huge
  // allocation: the drop names the varint instead of going out. The frame
  // stays small, so the framer passes it to conversion.
    RouterFixture fixture("badlength", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true, 0x08u);
    std::vector<std::uint8_t> payload{0xF0u, 0xA2u, 0x04u};
    payload.insert(payload.end(), 10u, 0x78u);
    fixture.deliver_frame(RouterFixture::kLogText, 0u, payload);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(logged_has(fixture.logged(), "bad varint")) << "the drop names the varint";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
}

TEST_F(RouterNode, OverlongArrayFromRosNamesOverBound)
{
  // A ROS sequence past the 64 KiB wire limit cannot pack, so the drop
  // names the bound instead of queueing.
    constexpr std::uint8_t kBig = 19u;
    RouterFixture fixture("bigarray", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(9u, 2u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> array_hash = installed_hash("std_msgs/msg/Int32MultiArray");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kBig, 0x09u, array_hash.data(), "std_msgs/msg/Int32MultiArray", "big"));
    fixture.drain();
    ASSERT_EQ(fixture.router().subscription_count(), 1u) << "the array topic is subscribed";
    auto pub = fixture.node()->create_publisher<std_msgs::msg::Int32MultiArray>("big", 10);
    std_msgs::msg::Int32MultiArray array;
    array.data.assign(70000u, 1);
    pub->publish(array);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(logged_has(fixture.logged(), "over bound")) << "the drop names the bound";
    EXPECT_TRUE(logged_has(fixture.logged(), "big")) << "the drop names the topic";
}

TEST_F(RouterNode, IdenticalEmptyHandshakeRebuilds)
{
    RouterFixture fixture("empty", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 0u, 512u));
    fixture.advance_past_boot_wait();
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    std::vector<std::uint8_t> ready = fixture.expect_one_frame();
    ASSERT_GE(ready.size(), 4u);
    EXPECT_EQ(ready[2], 0x06u) << "a READY";
    fixture.deliver_frame(kHelperControl, 1u, helper_hello(7u, 0u, 512u));
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    ready = fixture.expect_one_frame();
    ASSERT_GE(ready.size(), 4u);
    EXPECT_EQ(ready[2], 0x06u) << "a second READY, not an early return";
}

TEST_F(RouterNode, DropsMcuFramesOnSubscriptionTopics)
{
    RouterFixture fixture("wrongdir", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<geometry_msgs::msg::Twist> received;
    auto sub = fixture.node()->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10),
    [&received](const geometry_msgs::msg::Twist & msg) {received.push_back(msg);});
    fixture.deliver_frame(kCmdVel, 0u, std::vector<std::uint8_t>(48u, 0x00u));
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a host-to-MCU topic never publishes";
}

TEST_F(RouterNode, HoldsBackpressureOnAWedgedLink)
{
  // A 256-byte frame cap holds one 200-byte string per unit, so units and
  // frames stay one to one while the session saturates and refuses.
    RouterFixture fixture("wedged", remapped(), RouterParams{}, 256u);
    fixture.handshake(0x01u, 7u, true, 0x09u);
    EXPECT_EQ(fixture.router().subscription_count(), 2u) << "cmd_vel and log_text subscribed";
    fixture.block_link();
    auto pub = fixture.node()->create_publisher<std_msgs::msg::String>("log_text", 10);
    std_msgs::msg::String text;
    text.data = std::string(200u, 'l');
    for (int i = 0; i < 4; ++i) {
    pub->publish(text);
    spin_node(fixture.node());
    }
  // Each poll sends one frame into the blocked session; the first three
  // fill its 515-byte MCU window and the fourth is refused, so the pass
  // stops with that frame still queued. The steps are wide enough for the
  // bandwidth budget to cover one frame each.
    for (int i = 0; i < 10 && fixture.router().queued(RouterFixture::kLogText) > 1u; ++i) {
    fixture.advance(100u);
    }
    EXPECT_EQ(fixture.router().queued(RouterFixture::kLogText),
          1u) << "the refused frame stays queued";
    EXPECT_EQ(fixture.router().dropped(RouterFixture::kLogText),
          0u) << "the scheduler sheds nothing";
    EXPECT_TRUE(fixture.drain().empty()) << "nothing leaves while wedged";
    const auto wedged = fixture.router().next_deadline();
    ASSERT_TRUE(wedged.has_value());
    EXPECT_EQ(*wedged, std::chrono::milliseconds(3000))
        << "the heartbeat stands alone while the pacer holds for the link";
    fixture.allow_link();
    std::vector<std::vector<std::uint8_t>> user_units;
    for (int i = 0; i < 20 && user_units.size() < 4u; ++i) {
    fixture.advance(500u);
    for (const std::vector<std::uint8_t> & unit : fixture.drain()) {
      const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 4u && decoded[0] == RouterFixture::kLogText) {
        user_units.push_back(decoded);
      }
    }
    }
    ASSERT_EQ(user_units.size(), 4u) << "every queued frame flushes in order";
    EXPECT_EQ(user_units.front()[1], 0u) << "the first frame on a topic carries seq 0";
    EXPECT_EQ(user_units.back()[1], 3u) << "the refused frame goes out last with seq 3";
}

// covers: SES-27
TEST_F(RouterNode, PacerReportsTheNextPermit)
{
    RouterParams params;
    params.rate_limits = {{"cmd_vel", 4.0}};
    RouterFixture fixture("dl_pacer", remapped(), params);
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist first;
    first.linear.x = 1.0;
    pub->publish(first);
    // The publisher matches the subscription while the test spins: a first
    // publish lost to discovery would leave the pacer empty for the wrong
    // reason, so the test spins until the frame is out.
    bool framed = false;
    for (int i = 0; i < 10 && !framed; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      framed = !fixture.drain().empty();
    }
    ASSERT_TRUE(framed) << "the first frame leaves at once";
    geometry_msgs::msg::Twist second;
    second.linear.x = 2.0;
    pub->publish(second);
    spin_node(fixture.node());
    fixture.router().transmit();
    EXPECT_TRUE(fixture.drain().empty()) << "the second frame waits for its permit";
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(2750)) << "the pacer beats the heartbeat";
    fixture.advance(250);
    const auto units = fixture.drain();
    ASSERT_EQ(units.size(), 1u) << "the second frame leaves on its permit, with no heartbeat";
    EXPECT_EQ(fixture.checked_decode(units[0])[0], kCmdVel);
    const auto idle = fixture.router().next_deadline();
    ASSERT_TRUE(idle.has_value());
    EXPECT_EQ(*idle, std::chrono::milliseconds(3000));
}

// A refused topic names no repair: the verdict is hash mismatch, so only
// the heartbeat arms the timer.
TEST_F(RouterNode, RefusedTopicSetsNoRepair)
{
    RouterFixture fixture("dl_refused", remapped(), RouterParams{});
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kEchoVel, 0x00u, twist_hash.data(), "std_msgs/msg/Float32", "charge"));
    fixture.drain();
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(3000));
}

TEST_F(RouterNode, MissingRouteRepairIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_repair", remapped(), RouterParams{});
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100));
    fixture.advance(999);
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "no repair before the refill";
    fixture.advance(1000);
    EXPECT_EQ(fixture.router().publisher_count(), 61u) << "the repair runs on the refill";
}

// A frame for an announced topic with no route is dropped before
// conversion: the walk reported it ok while the creation budget held its
// endpoint back, so no publisher exists to take the payload.
TEST_F(RouterNode, FrameForMissingRouteDropsBeforeConversion)
{
    RouterFixture fixture("straymissing", remapped(), RouterParams{});
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "the last fill has no route";
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "fill0", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(76u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a frame for a missing route publishes nothing";
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "the stray frame creates no route";
    fixture.advance(1000);
    EXPECT_EQ(fixture.router().publisher_count(), 61u) << "the repair still heals the route";
}

// A pacer permit and a repair due land in one deadline pass, so the
// sooner helper compares instead of taking the first entry: the missing
// route is due before the pacer's next permit.
TEST_F(RouterNode, NextDeadlineTakesEarlierOfPacerAndRepair)
{
    RouterParams params;
    params.rate_limits = {{"cmd_vel", 4.0}};
    RouterFixture fixture("dl_both", remapped(), params);
    fixture.handshake();
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(9u, 61u));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, 76u, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    for (int i = 0; i < 60; ++i) {
      fixture.deliver_frame(kHelperControl, static_cast<std::uint8_t>(2u + i),
        helper_topic(static_cast<std::uint8_t>(1u + i), static_cast<std::uint8_t>(16u + i), 0x00u,
          float_hash.data(), "std_msgs/msg/Float32", "fill" + std::to_string(i)));
    }
    fixture.drain();
    EXPECT_EQ(fixture.router().subscription_count(), 1u) << "the subscription paces";
    EXPECT_EQ(fixture.router().publisher_count(), 59u) << "the last fill misses the budget";
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist first;
    first.linear.x = 1.0;
    pub->publish(first);
    bool framed = false;
    for (int i = 0; i < 10 && !framed; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      framed = !fixture.drain().empty();
    }
    ASSERT_TRUE(framed) << "the first frame leaves at once";
    geometry_msgs::msg::Twist second;
    second.linear.x = 2.0;
    pub->publish(second);
    spin_node(fixture.node());
    fixture.router().transmit();
    EXPECT_TRUE(fixture.drain().empty()) << "the second frame waits for its permit";
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100)) << "the repair beats the pacer";
}

// Two missing routes share one refill-spaced due date, so one deadline
// pass evaluates the sooner helper twice: the second missing route
// compares against the first instead of an empty deadline.
TEST_F(RouterNode, NextDeadlineTakesEarliestRepair)
{
    RouterFixture fixture("dl_tworepair", remapped(), RouterParams{});
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 62);
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "two fills miss the budget";
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100))
        << "the first missing route arms the timer";
}

// The handshake can also complete on the receive path, before any poll
// runs the repairs: the deadline still names the missing route, whose
// repair has no record yet.
TEST_F(RouterNode, ReceivePathReportsRepairBeforeFirstPoll)
{
  // Without node interfaces no service endpoint can be created, so the
  // handshake reports the service ok while no route serves it.
    RouterFixture fixture("dl_recv", remapped(), RouterParams{}, 512u, true, SessionConfig(),
      true, false);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.script_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    EXPECT_TRUE(fixture.router().receive());
    fixture.advance_past_boot_wait();
    fixture.script_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 0u,
        helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 1u,
        helper_service_declare(1u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "spare"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 2u, std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
    // No poll ran yet, so the repair has no record: the deadline still
    // names it through the missing entry.
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100));
}

// covers: SES-46
TEST_F(RouterNode, ThrottlesPackedPayloadDropWarningsWhileGapsStayExact)
{
    RouterFixture fixture("throttle", remapped(), RouterParams{});
    fixture.handshake();
    constexpr int kDrops = 50;
    for (int i = 0; i < kDrops; ++i) {
    fixture.deliver_frame(kBattery, static_cast<std::uint8_t>(2 * i),
      std::vector<std::uint8_t>{0x00u});
    }
    std::size_t warnings = 0;
    for (const auto & line : fixture.logged()) {
    if (line.find("dropped packed payload") != std::string::npos) {
      ++warnings;
    }
    }
    EXPECT_LE(warnings, 2u) << "fifty drops warn at most twice in one interval";
    std::uint32_t gaps = 0;
    for (const auto & topic : fixture.router().diagnostics().topics) {
    if (topic.topic_id == kBattery) {
      gaps = topic.seq_gaps;
    }
    }
    EXPECT_EQ(gaps, static_cast<std::uint32_t>(kDrops - 1)) << "every gap still counts";
    // Heartbeats keep the link alive across the hold: without MCU traffic
    // the link times out first and the re-emitted warning never comes.
    for (int step = 0; step < 6; ++step) {
    fixture.advance(1000u);
    fixture.deliver_frame(4u, static_cast<std::uint8_t>(step),
      std::vector<std::uint8_t>(8u, 0u));
    }
    fixture.deliver_frame(kBattery, 100u, std::vector<std::uint8_t>{0x00u});
    bool accounted = false;
    for (const auto & line : fixture.logged()) {
    if (line.find("similar") != std::string::npos) {
      accounted = true;
    }
    }
    EXPECT_TRUE(accounted) << "the re-emitted warning accounts the suppressed drops";
}

// covers: LOG-5
TEST_F(RouterNode, SanitisesDeviceTextInTheLogSink)
{
    RouterFixture fixture("sanitise", remapped(), RouterParams{});
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 1u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::string evil("bad\x07name", 8u);
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", evil));
    fixture.drain();
    EXPECT_TRUE(logged_has(fixture.logged(), "bad\\x07name"))
        << "the refused name is still named, escaped";
    for (const auto & line : fixture.logged()) {
    for (unsigned char byte : line) {
      EXPECT_GE(byte, 0x20u) << "no raw control byte reaches the sink: " << line;
    }
    }
}
}  // namespace
}  // namespace test
}  // namespace r2s_bridge
