// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The packed to CDR converter against rclcpp serialization: every message
// vector converts byte-identically, the plan caches per type, and the field
// index order matches the MCU codec's report order.
// covers: ENC-1, ENC-2, ENC-3, ENC-4, ENC-5, ENC-6, ENC-7, ENC-8, ENC-9
// covers: ENC-10, ENC-11, ENC-14, ENC-16, ENC-17, ENC-18
// covers: VAR-1, VAR-2, VAR-3, VAR-4
#include <gtest/gtest.h>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/byte.hpp>
#include <std_msgs/msg/char.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "r2s_bridge/converter.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

std::vector<std::uint8_t> bytes_of(const std::string & hex)
{
  std::vector<std::uint8_t> bytes;
  std::istringstream in(hex);
  std::string pair;
  while (in >> pair) {
    bytes.push_back(static_cast<std::uint8_t>(std::stoul(pair, nullptr, 16)));
  }
  return bytes;
}

std::string hex_of(const std::vector<std::uint8_t> & bytes)
{
  std::ostringstream out;
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    if (i != 0) {
      out << ' ';
    }
    out << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(bytes[i]);
  }
  return out.str();
}

// Little-endian bytes of an integer value, whatever the host order is.
std::vector<std::uint8_t> le_u64(std::uint64_t value, std::size_t count)
{
  std::vector<std::uint8_t> out;
  for (std::size_t i = 0; i < count; ++i) {
    out.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
  }
  return out;
}

std::vector<std::uint8_t> le_double(double value)
{
  std::uint64_t raw = 0;
  std::memcpy(&raw, &value, sizeof raw);
  return le_u64(raw, 8);
}

std::vector<std::uint8_t> le_float(float value)
{
  std::uint32_t raw = 0;
  std::memcpy(&raw, &value, sizeof raw);
  return le_u64(raw, 4);
}

template<typename T> std::vector<std::uint8_t> serialize_ref(const T & msg)
{
  // The middleware leaves CDR alignment padding unwritten; zeroing an
  // oversized buffer first makes the reference bytes deterministic, the
  // same way the converter does. A message outgrowing the initial buffer
  // is zeroed and serialized a second time.
  constexpr std::size_t kCapacity = 4096;
  rclcpp::Serialization<T> serializer;
  rclcpp::SerializedMessage serialized(kCapacity);
  rcl_serialized_message_t & rcl = serialized.get_rcl_serialized_message();
  std::memset(rcl.buffer, 0, rcl.buffer_capacity);
  serializer.serialize_message(&msg, &serialized);
  if (rcl.buffer_capacity > kCapacity) {
    std::memset(rcl.buffer, 0, rcl.buffer_capacity);
    serializer.serialize_message(&msg, &serialized);
  }
  return {rcl.buffer, rcl.buffer + rcl.buffer_length};
}

// The host side of [ENC-11]: binary64 through binary32 with roundTiesToEven,
// carried out by the hardware conversion.
double narrow_to_host(double value)
{
  return static_cast<double>(static_cast<float>(value));
}

double yaml_double(const YAML::Node & node, bool narrow)
{
  double value = 0;
  if (node.IsMap()) {
    std::uint64_t raw = std::stoull(node["bits"].as<std::string>(), nullptr, 16);
    std::memcpy(&value, &raw, sizeof value);
    return value;
  }
  value = node.as<double>();
  return narrow ? narrow_to_host(value) : value;
}

float yaml_float(const YAML::Node & node)
{
  if (node.IsMap()) {
    std::uint32_t raw =
      static_cast<std::uint32_t>(std::stoul(node["bits"].as<std::string>(), nullptr, 16));
    float value = 0;
    std::memcpy(&value, &raw, sizeof value);
    return value;
  }
  return node.as<float>();
}

void fill_header(std_msgs::msg::Header & header, const YAML::Node & node)
{
  header.stamp.sec = node["stamp"]["sec"].as<std::int32_t>();
  header.stamp.nanosec = node["stamp"]["nanosec"].as<std::uint32_t>();
  header.frame_id = node["frame_id"].as<std::string>();
}

void fill_transform(geometry_msgs::msg::Transform & transform, const YAML::Node & node, bool narrow)
{
  transform.translation.x = yaml_double(node["translation"]["x"], narrow);
  transform.translation.y = yaml_double(node["translation"]["y"], narrow);
  transform.translation.z = yaml_double(node["translation"]["z"], narrow);
  transform.rotation.x = yaml_double(node["rotation"]["x"], narrow);
  transform.rotation.y = yaml_double(node["rotation"]["y"], narrow);
  transform.rotation.z = yaml_double(node["rotation"]["z"], narrow);
  transform.rotation.w = yaml_double(node["rotation"]["w"], narrow);
}

void fill_transform_stamped(
  geometry_msgs::msg::TransformStamped & stamped, const YAML::Node & node,
  bool narrow)
{
  fill_header(stamped.header, node["header"]);
  stamped.child_frame_id = node["child_frame_id"].as<std::string>();
  fill_transform(stamped.transform, node["transform"], narrow);
}

void expect_cdr(
  Converter & converter, const std::string & type, bool narrow,
  const std::vector<std::uint8_t> & payload, const std::vector<std::uint8_t> & want,
  const std::string & trace)
{
  SCOPED_TRACE(trace);
  std::vector<std::uint8_t> cdr;
  const ConvertResult result = converter.to_cdr(type, narrow, payload.data(), payload.size(), cdr);
  ASSERT_EQ(result.fail, ConvertFail::kNone) << "field " << static_cast<int>(result.field);
  if (cdr != want) {
    ADD_FAILURE() << "CDR differs\n got: " << hex_of(cdr) << "\nwant: " << hex_of(want);
  }
}

}  // namespace

TEST(ConverterVectors, MatchesRclcppSerializationForEveryVector)
{
    Converter converter;
    std::vector<std::filesystem::path> files;
    for (const auto & entry : std::filesystem::directory_iterator(R2S_MESSAGES_VECTOR_DIR)) {
    if (entry.path().extension() == ".yaml") {
      files.push_back(entry.path());
    }
    }
    std::sort(files.begin(), files.end());
    ASSERT_FALSE(files.empty()) << "no message vectors found";

    for (const auto & file : files) {
    const YAML::Node node = YAML::LoadFile(file);
    const std::string name = node["name"].as<std::string>();
    const std::string type = node["type"].as<std::string>();
    const bool narrow = node["profile"]["narrow_float64"].as<bool>();
    const std::vector<std::uint8_t> payload = bytes_of(node["payload"].as<std::string>());
    SCOPED_TRACE(name);
    if (node["rejects"].IsDefined() || node["definitions"].IsDefined()) {
      continue;  // inline custom types and rejections run in ConverterVectorsCustom below
    }
    if (type == "std_msgs/msg/Float32") {
      std_msgs::msg::Float32 msg;
      const YAML::Node data = node["message"]["data"];
      ASSERT_FALSE(narrow) << "no narrow Float32 vector exists";
      if (data.IsMap()) {
        std::uint32_t raw =
          static_cast<std::uint32_t>(std::stoul(data["bits"].as<std::string>(), nullptr, 16));
        std::memcpy(&msg.data, &raw, sizeof raw);
      } else {
        msg.data = data.as<float>();
      }
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else if (type == "geometry_msgs/msg/Twist") {
      geometry_msgs::msg::Twist msg;
      msg.linear.x = yaml_double(node["message"]["linear"]["x"], narrow);
      msg.linear.y = yaml_double(node["message"]["linear"]["y"], narrow);
      msg.linear.z = yaml_double(node["message"]["linear"]["z"], narrow);
      msg.angular.x = yaml_double(node["message"]["angular"]["x"], narrow);
      msg.angular.y = yaml_double(node["message"]["angular"]["y"], narrow);
      msg.angular.z = yaml_double(node["message"]["angular"]["z"], narrow);
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else if (type == "sensor_msgs/msg/Range") {
      sensor_msgs::msg::Range msg;
      const YAML::Node message = node["message"];
      fill_header(msg.header, message["header"]);
      msg.radiation_type = message["radiation_type"].as<std::uint8_t>();
      msg.field_of_view = yaml_float(message["field_of_view"]);
      msg.min_range = yaml_float(message["min_range"]);
      msg.max_range = yaml_float(message["max_range"]);
      msg.range = yaml_float(message["range"]);
      msg.variance = yaml_float(message["variance"]);
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else if (type == "sensor_msgs/msg/Imu") {
      sensor_msgs::msg::Imu msg;
      const YAML::Node message = node["message"];
      fill_header(msg.header, message["header"]);
      msg.orientation.x = yaml_double(message["orientation"]["x"], narrow);
      msg.orientation.y = yaml_double(message["orientation"]["y"], narrow);
      msg.orientation.z = yaml_double(message["orientation"]["z"], narrow);
      msg.orientation.w = yaml_double(message["orientation"]["w"], narrow);
      std::size_t covariance = 0;
      for (const YAML::Node value : message["orientation_covariance"]) {
        msg.orientation_covariance[covariance++] = yaml_double(value, narrow);
      }
      ASSERT_EQ(covariance, 9u) << name;
      msg.angular_velocity.x = yaml_double(message["angular_velocity"]["x"], narrow);
      msg.angular_velocity.y = yaml_double(message["angular_velocity"]["y"], narrow);
      msg.angular_velocity.z = yaml_double(message["angular_velocity"]["z"], narrow);
      covariance = 0;
      for (const YAML::Node value : message["angular_velocity_covariance"]) {
        msg.angular_velocity_covariance[covariance++] = yaml_double(value, narrow);
      }
      ASSERT_EQ(covariance, 9u) << name;
      msg.linear_acceleration.x = yaml_double(message["linear_acceleration"]["x"], narrow);
      msg.linear_acceleration.y = yaml_double(message["linear_acceleration"]["y"], narrow);
      msg.linear_acceleration.z = yaml_double(message["linear_acceleration"]["z"], narrow);
      covariance = 0;
      for (const YAML::Node value : message["linear_acceleration_covariance"]) {
        msg.linear_acceleration_covariance[covariance++] = yaml_double(value, narrow);
      }
      ASSERT_EQ(covariance, 9u) << name;
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else if (type == "sensor_msgs/msg/JointState") {
      sensor_msgs::msg::JointState msg;
      const YAML::Node message = node["message"];
      fill_header(msg.header, message["header"]);
      for (const YAML::Node value : message["name"]) {
        msg.name.push_back(value.as<std::string>());
      }
      for (const YAML::Node value : message["position"]) {
        msg.position.push_back(yaml_double(value, narrow));
      }
      for (const YAML::Node value : message["velocity"]) {
        msg.velocity.push_back(yaml_double(value, narrow));
      }
      for (const YAML::Node value : message["effort"]) {
        msg.effort.push_back(yaml_double(value, narrow));
      }
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else if (type == "geometry_msgs/msg/TransformStamped") {
      geometry_msgs::msg::TransformStamped msg;
      fill_transform_stamped(msg, node["message"], narrow);
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else if (type == "tf2_msgs/msg/TFMessage") {
      tf2_msgs::msg::TFMessage msg;
      for (const YAML::Node stamped : node["message"]["transforms"]) {
        geometry_msgs::msg::TransformStamped entry;
        fill_transform_stamped(entry, stamped, narrow);
        msg.transforms.push_back(entry);
      }
      expect_cdr(converter, type, narrow, payload, serialize_ref(msg), name);
    } else {
      FAIL() << "no reference for vector type " << type;
    }
    }
}

TEST(ConverterCache, BuildsOnePlanPerType)
{
    Converter converter;
    const std::vector<std::uint8_t> payload{0x00, 0x00, 0xC0, 0x3F};
    std::vector<std::uint8_t> cdr;
    EXPECT_EQ(converter.to_cdr("std_msgs/msg/Float32", false, payload.data(), payload.size(),
        cdr).fail,
              ConvertFail::kNone);
    EXPECT_EQ(converter.to_cdr("std_msgs/msg/Float32", false, payload.data(), payload.size(),
        cdr).fail,
              ConvertFail::kNone);
    const std::vector<std::uint8_t> twist(48, 0);
    EXPECT_EQ(converter.to_cdr("geometry_msgs/msg/Twist", false, twist.data(), twist.size(),
        cdr).fail,
              ConvertFail::kNone);
    EXPECT_EQ(converter.cached_plan_count(), 2u);
}

TEST(ConverterErrors, ReportsTheDepthFirstFieldIndex)
{
    Converter converter;
    const std::vector<std::uint8_t> twist(48, 0);
    const std::vector<std::uint8_t> narrow_twist(24, 0);
    std::vector<std::uint8_t> cdr;

    auto convert = [&](const std::string & type, bool narrow,
    const std::vector<std::uint8_t> & payload) {
      return converter.to_cdr(type, narrow, payload.data(), payload.size(), cdr);
    };

  // Twist counts the nested field itself, then its children: linear is 0,
  // linear.x is 1, angular is 4, angular.z is 7.
    ConvertResult result = convert("geometry_msgs/msg/Twist", false,
                                   std::vector<std::uint8_t>(twist.begin(), twist.begin() + 47));
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 7u);

    result = convert("geometry_msgs/msg/Twist", true,
                     std::vector<std::uint8_t>(narrow_twist.begin(), narrow_twist.begin() + 3));
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 1u);

    std::vector<std::uint8_t> trailing(49, 0);
    result = convert("geometry_msgs/msg/Twist", false, trailing);
    EXPECT_EQ(result.fail, ConvertFail::kTrailing);
    EXPECT_EQ(result.field, 0xFFu);

    result = convert("std_msgs/msg/Float32", false, {});
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

  // An empty JointState is 13 bytes; without its last byte the effort
  // count is missing, and the converter names the effort field.
    const std::vector<std::uint8_t> empty_joints(13, 0);
    result = convert("sensor_msgs/msg/JointState", false,
                     std::vector<std::uint8_t>(empty_joints.begin(), empty_joints.begin() + 12));
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 8u);

    result = convert("no_such_pkg/msg/Nope", false, twist);
    EXPECT_EQ(result.fail, ConvertFail::kUnknownType);
    EXPECT_EQ(result.field, 0xFFu);

    result = convert("Float32", false, twist);
    EXPECT_EQ(result.fail, ConvertFail::kUnknownType);
    EXPECT_EQ(result.field, 0xFFu);
}

TEST(ConverterErrors, SaturatesFieldIndexPast255)
{
  // A sequence of nested messages revisits its children per element, so 64
  // point fields walk the counter to index 260: truncating the last name
  // reports 0xFF ([ERR-4]), the way the MCU codec saturates, instead of
  // wrapping past the u8. The sequence pre-check passes because the short
  // read hides inside one long name.
  Converter converter;
  std::vector<std::uint8_t> payload(9 + 8, 0);
  payload.push_back(0x40u);
  for (int i = 0; i < 63; ++i) {
    payload.push_back(0x00u);
    payload.insert(payload.end(), 9, 0);
  }
  payload.push_back(0x64u);
  payload.insert(payload.end(), 99, 0x78u);
  std::vector<std::uint8_t> cdr;
  const ConvertResult result = converter.to_cdr("sensor_msgs/msg/PointCloud2", false,
    payload.data(), payload.size(), cdr);
  EXPECT_EQ(result.fail, ConvertFail::kTruncated);
  EXPECT_EQ(result.field, 0xFFu);
}

TEST(ConverterErrors, NamesSharedIndexInsideScalarArray)
{
  // Scalar array elements share their field's index: truncating the second
  // name reports the name field, exercising the element error path.
  Converter converter;
  std::vector<std::uint8_t> payload(9, 0);
  payload.push_back(0x02u);
  payload.push_back(0x01u);
  payload.push_back(0x61u);
  payload.push_back(0x05u);
  payload.push_back(0x61u);
  payload.push_back(0x62u);
  std::vector<std::uint8_t> cdr;
  const ConvertResult result = converter.to_cdr("sensor_msgs/msg/JointState", false,
    payload.data(), payload.size(), cdr);
  EXPECT_EQ(result.fail, ConvertFail::kTruncated);
  EXPECT_EQ(result.field, 5u);
}

TEST(ConverterFieldPath, NamesTheOffendingField)
{
    Converter converter;
    EXPECT_EQ(converter.field_path("std_msgs/msg/Float32", 0), "data");
    EXPECT_EQ(converter.field_path("std_msgs/msg/Float32", 1), "");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 0), "linear");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 1), "linear.x");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 3), "linear.z");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 4), "angular");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 5), "angular.x");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 7), "angular.z");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/Twist", 8), "");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 0), "header");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 1), "header.stamp");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 2), "header.stamp.sec");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 3), "header.stamp.nanosec");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 4), "header.frame_id");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 5), "orientation");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 6), "orientation.x");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 9), "orientation.w");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 10), "orientation_covariance");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 11), "angular_velocity");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Imu", 20), "linear_acceleration_covariance");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Range", 0), "header");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Range", 4), "header.frame_id");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Range", 5), "radiation_type");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Range", 10), "variance");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/Range", 11), "");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/JointState", 0), "header");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/JointState", 4), "header.frame_id");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/JointState", 5), "name");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/JointState", 6), "position");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/JointState", 8), "effort");
    EXPECT_EQ(converter.field_path("sensor_msgs/msg/JointState", 9), "");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 0), "header");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 1), "header.stamp");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 4), "header.frame_id");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 5), "poses");
  // Anything inside or after a nested-message sequence depends on its
  // runtime count, which the type alone cannot name.
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 6), "");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 10), "");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 14), "");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 15), "");
    EXPECT_EQ(converter.field_path("geometry_msgs/msg/PoseArray", 23), "");
    EXPECT_EQ(converter.field_path("no_such_pkg/msg/Nope", 0), "");
}
TEST(ConverterScalars, ConvertsEveryIntegerWidth)
{
    Converter converter;

    const auto check = [&](const std::string & type, const std::vector<std::uint8_t> & payload,
    const std::vector<std::uint8_t> & want) {
      expect_cdr(converter, type, false, payload, want, type);
    };

    std_msgs::msg::Int8 int8;
    int8.data = -5;
    check("std_msgs/msg/Int8", le_u64(static_cast<std::uint64_t>(0xFB), 1), serialize_ref(int8));

    std_msgs::msg::UInt8 uint8;
    uint8.data = 250;
    check("std_msgs/msg/UInt8", le_u64(250, 1), serialize_ref(uint8));

    std_msgs::msg::Int16 int16;
    int16.data = -300;
    check("std_msgs/msg/Int16",
        le_u64(static_cast<std::uint64_t>(static_cast<std::uint16_t>(-300)), 2),
          serialize_ref(int16));

    std_msgs::msg::UInt16 uint16;
    uint16.data = 60000;
    check("std_msgs/msg/UInt16", le_u64(60000, 2), serialize_ref(uint16));

    std_msgs::msg::Int32 int32;
    int32.data = -70000;
    check("std_msgs/msg/Int32",
        le_u64(static_cast<std::uint64_t>(static_cast<std::uint32_t>(-70000)), 4),
          serialize_ref(int32));

    std_msgs::msg::UInt32 uint32;
    uint32.data = 3000000000u;
    check("std_msgs/msg/UInt32", le_u64(3000000000u, 4), serialize_ref(uint32));

    std_msgs::msg::Int64 int64;
    int64.data = -1;
    check("std_msgs/msg/Int64", le_u64(0xFFFFFFFFFFFFFFFFu, 8), serialize_ref(int64));

    std_msgs::msg::UInt64 uint64;
    uint64.data = 0xFFFFFFFFFFFFFFFFu;
    check("std_msgs/msg/UInt64", le_u64(0xFFFFFFFFFFFFFFFFu, 8), serialize_ref(uint64));

    std_msgs::msg::Byte byte;
    byte.data = 0xABu;
    check("std_msgs/msg/Byte", le_u64(0xAB, 1), serialize_ref(byte));

    std_msgs::msg::Char ch;
    ch.data = 65;
    check("std_msgs/msg/Char", le_u64(65, 1), serialize_ref(ch));

    std_msgs::msg::Bool boolean;
    boolean.data = true;
    check("std_msgs/msg/Bool", {0x01}, serialize_ref(boolean));

    std_msgs::msg::Float64 float64;
    float64.data = 1.1;
    check("std_msgs/msg/Float64", le_double(1.1), serialize_ref(float64));

    std_msgs::msg::Float64 narrow;
    narrow.data = narrow_to_host(1.5);
    expect_cdr(converter, "std_msgs/msg/Float64", true, le_float(1.5F), serialize_ref(narrow),
               "narrow Float64");

    std::vector<std::uint8_t> cdr;
    ConvertResult result =
    converter.to_cdr("std_msgs/msg/Bool", false, std::vector<std::uint8_t>{0x02}.data(), 1, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kBadBool);
    EXPECT_EQ(result.field, 0u);

    result = converter.to_cdr("std_msgs/msg/Bool", false, cdr.data(), 0, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

    result = converter.to_cdr("std_msgs/msg/Int16", false, std::vector<std::uint8_t>{0x12}.data(),
        1, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

    result = converter.to_cdr("std_msgs/msg/Int8", false, cdr.data(), 0, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

    result = converter.to_cdr("std_msgs/msg/Int32", false,
        std::vector<std::uint8_t>{0x01, 0x02, 0x03}.data(),
                              3, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

    result =
    converter.to_cdr("std_msgs/msg/Int64", false,
                         std::vector<std::uint8_t>{0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07}.data(),
        7, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
}

TEST(ConverterStrings, ConvertsLengthsAndRejectsBadOnes)
{
    Converter converter;

    std_msgs::msg::String hi;
    hi.data = "hi";
    expect_cdr(converter, "std_msgs/msg/String", false, {0x02, 'h', 'i'}, serialize_ref(hi), "hi");

    std_msgs::msg::String empty;
    expect_cdr(converter, "std_msgs/msg/String", false, {0x00}, serialize_ref(empty), "empty");

    const std::string long_text(130, 'a');
    std_msgs::msg::String long_msg;
    long_msg.data = long_text;
    std::vector<std::uint8_t> long_payload{0x82, 0x01};
    long_payload.insert(long_payload.end(), long_text.begin(), long_text.end());
    expect_cdr(converter, "std_msgs/msg/String", false, long_payload, serialize_ref(long_msg),
        "long");

    std::vector<std::uint8_t> cdr;
    const auto convert = [&](const std::vector<std::uint8_t> & payload) {
      return converter.to_cdr("std_msgs/msg/String", false, payload.data(), payload.size(), cdr);
    };

    ConvertResult result = convert({0x01, 0x00});
    EXPECT_EQ(result.fail, ConvertFail::kNulInString);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x82});
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x82, 0x80});
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x80, 0x80, 0x80});
    EXPECT_EQ(result.fail, ConvertFail::kBadVarint);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x80, 0x00});
    EXPECT_EQ(result.fail, ConvertFail::kBadVarint);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x80, 0x80, 0x00});
    EXPECT_EQ(result.fail, ConvertFail::kBadVarint);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x80, 0x80, 0x04});
    EXPECT_EQ(result.fail, ConvertFail::kBadVarint);
    EXPECT_EQ(result.field, 0u);

    result = convert({0x02, 'h'});
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
}

TEST(ConverterSequences, ConvertsJointState)
{
    Converter converter;
    sensor_msgs::msg::JointState msg;
    msg.name = {"a", "bb"};
    msg.position = {1.5, -2.0};

    std::vector<std::uint8_t> payload(9, 0x00);
    payload.insert(payload.end(), {0x02, 0x01, 'a', 0x02, 'b', 'b', 0x02});
    const std::vector<std::uint8_t> one_half = le_double(1.5);
    const std::vector<std::uint8_t> minus_two = le_double(-2.0);
    payload.insert(payload.end(), one_half.begin(), one_half.end());
    payload.insert(payload.end(), minus_two.begin(), minus_two.end());
    payload.push_back(0x00);
    payload.push_back(0x00);
    expect_cdr(converter, "sensor_msgs/msg/JointState", false, payload, serialize_ref(msg),
        "joint state");
}

TEST(ConverterSequences, ReportsSequenceFieldIndices)
{
    Converter converter;
    std::vector<std::uint8_t> cdr;
    const auto convert = [&](const std::vector<std::uint8_t> & payload) {
      return converter.to_cdr("sensor_msgs/msg/JointState", false, payload.data(), payload.size(),
          cdr);
    };

    ConvertResult result = convert(std::vector<std::uint8_t>(9, 0x00));
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 5u);

    std::vector<std::uint8_t> bad_count(9, 0x00);
    bad_count.insert(bad_count.end(), {0x80, 0x80, 0x80});
    result = convert(bad_count);
    EXPECT_EQ(result.fail, ConvertFail::kBadVarint);
    EXPECT_EQ(result.field, 5u);

    std::vector<std::uint8_t> names(9, 0x00);
    names.insert(names.end(), {0x01, 0x01, 'a', 0x01, 0x00, 0x00, 0x00});
    result = convert(names);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 6u);
}

TEST(ConverterSequences, ConvertsPoseArray)
{
    Converter converter;
    geometry_msgs::msg::PoseArray msg;
    msg.poses.resize(1);

    std::vector<std::uint8_t> payload(9, 0x00);
    payload.push_back(0x01);
    payload.insert(payload.end(), 48, 0x00);
    const std::vector<std::uint8_t> one = le_double(1.0);
    payload.insert(payload.end(), one.begin(), one.end());
    expect_cdr(converter, "geometry_msgs/msg/PoseArray", false, payload, serialize_ref(msg),
        "pose array");
}

TEST(ConverterSequences, RejectsAMalformedSequenceCount)
{
    Converter converter;
    std::vector<std::uint8_t> cdr;
    std::vector<std::uint8_t> payload(9, 0x00);
    payload.insert(payload.end(), {0xF0u, 0xA2u, 0x04u});
    payload.insert(payload.end(), 10, 0x00);
    const ConvertResult result =
    converter.to_cdr("geometry_msgs/msg/PoseArray", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kBadVarint);
    EXPECT_EQ(result.field, 5u);
}

TEST(ConverterSequences, RefusesAnEncodeOverBoundSequence)
{
    Converter converter;
    std_msgs::msg::Int32MultiArray msg;
    msg.data.assign(70000u, 1);
    const std::vector<std::uint8_t> cdr = serialize_ref(msg);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("std_msgs/msg/Int32MultiArray", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
}

TEST(ConverterSequences, RefusesPoseCountsBeyondRemainingPayload)
{
    Converter converter;
    std::vector<std::uint8_t> cdr;
    const auto convert = [&](const std::vector<std::uint8_t> & payload) {
      return converter.to_cdr("geometry_msgs/msg/PoseArray", false, payload.data(), payload.size(),
          cdr);
    };

  // poses is 5: a count the remaining bytes cannot hold names it before
  // any resize, so the inner fields are never reached.
    std::vector<std::uint8_t> mid(9, 0x00);
    mid.push_back(0x01);
    mid.insert(mid.end(), 10, 0x00);
    ConvertResult result = convert(mid);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 5u);

    std::vector<std::uint8_t> two(9, 0x00);
    two.push_back(0x02);
    two.insert(two.end(), 111, 0x00);
    result = convert(two);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 5u);
}

TEST(ConverterNested, ReportsNestedFieldIndices)
{
    Converter converter;
    std::vector<std::uint8_t> cdr;
    std::vector<std::uint8_t> payload{0x04, 0x03, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x03, 'i',
    'm', 'u'};
    payload.insert(payload.end(), 10, 0x00);
    const ConvertResult result =
    converter.to_cdr("sensor_msgs/msg/Imu", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 7u);
}

TEST(ConverterNested, ConvertsImuWithFixedArrays)
{
    Converter converter;
    sensor_msgs::msg::Imu msg;
    msg.header.stamp.sec = 0x01020304;
    msg.header.frame_id = "imu";

    std::vector<std::uint8_t> payload{0x04, 0x03, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x03, 'i',
    'm', 'u'};
    payload.insert(payload.end(), 3 * 8, 0x00);
    const std::vector<std::uint8_t> one = le_double(1.0);
    payload.insert(payload.end(), one.begin(), one.end());
    payload.insert(payload.end(), 33 * 8, 0x00);
    expect_cdr(converter, "sensor_msgs/msg/Imu", false, payload, serialize_ref(msg), "imu");
}

namespace
{

using rosidl_runtime_cpp::MessageInitialization;
using rosidl_typesupport_introspection_cpp::MessageMember;
using rosidl_typesupport_introspection_cpp::MessageMembers;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_INT32;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT16;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT64;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT8;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_WSTRING;

void fake_noop_init(void *, MessageInitialization)
{
}

void fake_noop_fini(void * memory)
{
  (void)memory;
}

rosidl_message_type_support_t fake_ts_for(const MessageMembers *members)
{
  rosidl_message_type_support_t handle;
  std::memset(&handle, 0, sizeof handle);
  handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
  handle.data = members;
  return handle;
}

TEST(ConverterPlans, RefusesKindsWithoutAWireForm)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_WSTRING;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Wstring";
    members.member_count_ = 1;
    members.size_of_ = sizeof(std::uint16_t);
    members.members_ = &member;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Wstring", &handle));

    std::vector<std::uint8_t> cdr;
    const std::vector<std::uint8_t> payload{0x00};
    const ConvertResult result =
    converter.to_cdr("fake/msg/Wstring", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
    EXPECT_EQ(result.field, 0u);
}

TEST(ConverterPlans, RefusesNullHandles)
{
    Converter converter;
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/Null", nullptr));
    const rosidl_message_type_support_t handle = fake_ts_for(nullptr);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NullData", &handle));

    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_UINT8;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "NoInit";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t no_init = fake_ts_for(&members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoInit", &no_init));
    members.init_function = fake_noop_init;
    members.fini_function = nullptr;
    const rosidl_message_type_support_t no_fini = fake_ts_for(&members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoFini", &no_fini));
}
TEST(ConverterPlans, RefusesMoreThan255Fields)
{
    Converter converter;
    static MessageMember many[256];
    for (auto & member : many) {
    member.name_ = "f";
    member.type_id_ = ROS_TYPE_UINT8;
    }
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Wide";
    members.member_count_ = 256;
    members.size_of_ = 256;
    members.members_ = many;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/Wide", &handle));
}

TEST(ConverterPlans, RefusesDeepNesting)
{
    Converter converter;
    static MessageMembers levels[40];
    static MessageMember links[40];
    static rosidl_message_type_support_t nested[40];
    for (int i = 39; i >= 0; --i) {
    nested[i] = fake_ts_for(&levels[i]);
    }
    for (int i = 0; i < 39; ++i) {
    links[i].name_ = "child";
    links[i].type_id_ = ROS_TYPE_MESSAGE;
    links[i].members_ = &nested[i + 1];
    levels[i].message_namespace_ = "fake";
    levels[i].message_name_ = "Deep";
    levels[i].member_count_ = 1;
    levels[i].size_of_ = 1;
    levels[i].members_ = &links[i];
    levels[i].init_function = fake_noop_init;
    levels[i].fini_function = fake_noop_fini;
    }
    links[39].name_ = "leaf";
    links[39].type_id_ = ROS_TYPE_UINT8;
    levels[39].message_namespace_ = "fake";
    levels[39].message_name_ = "Deep";
    levels[39].member_count_ = 1;
    levels[39].size_of_ = 1;
    levels[39].members_ = &links[39];
    levels[39].init_function = fake_noop_init;
    levels[39].fini_function = fake_noop_fini;
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/Deep", &nested[0]));
}

TEST(ConverterPlans, InstallsPlansWithLongNestedNames)
{
    Converter converter;
    MessageMember inner_field{};
    inner_field.name_ = "averylongfieldname2";
    inner_field.type_id_ = ROS_TYPE_UINT8;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "InnerWithALongName";
    inner.member_count_ = 1;
    inner.size_of_ = 1;
    inner.members_ = &inner_field;
    rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember outer_field{};
    outer_field.name_ = "averylongfieldname1";
    outer_field.type_id_ = ROS_TYPE_MESSAGE;
    outer_field.members_ = &inner_handle;
    MessageMembers outer{};
    outer.message_namespace_ = "fake";
    outer.message_name_ = "OuterWithALongName";
    outer.member_count_ = 1;
    outer.size_of_ = 1;
    outer.members_ = &outer_field;
    outer.init_function = fake_noop_init;
    outer.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t outer_handle = fake_ts_for(&outer);
    EXPECT_TRUE(converter.install_plan_for_test("fake/msg/Longs", &outer_handle));
}

TEST(ConverterPlans, RefusesMissingArrayAccessors)
{
    Converter converter;
    MessageMember fixed{};
    fixed.name_ = "data";
    fixed.type_id_ = ROS_TYPE_UINT8;
    fixed.is_array_ = true;
    fixed.array_size_ = 3;
    MessageMembers fixed_members{};
    fixed_members.message_namespace_ = "fake";
    fixed_members.message_name_ = "NoGet";
    fixed_members.member_count_ = 1;
    fixed_members.size_of_ = 3;
    fixed_members.members_ = &fixed;
    fixed_members.init_function = fake_noop_init;
    fixed_members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t fixed_handle = fake_ts_for(&fixed_members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoGet", &fixed_handle));

    MessageMember bounded{};
    bounded.name_ = "data";
    bounded.type_id_ = ROS_TYPE_UINT8;
    bounded.is_array_ = true;
    bounded.is_upper_bound_ = true;
    bounded.array_size_ = 5;
    MessageMembers bounded_members{};
    bounded_members.message_namespace_ = "fake";
    bounded_members.message_name_ = "NoResize";
    bounded_members.member_count_ = 1;
    bounded_members.size_of_ = 1;
    bounded_members.members_ = &bounded;
    bounded_members.init_function = fake_noop_init;
    bounded_members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t bounded_handle = fake_ts_for(&bounded_members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoResize", &bounded_handle));
}

TEST(ConverterPlans, RefusesMissingNestedData)
{
    Converter converter;
    MessageMembers nested{};
    nested.message_namespace_ = "fake";
    nested.message_name_ = "NoData";
    nested.member_count_ = 0;
    nested.members_ = nullptr;
    nested.init_function = fake_noop_init;
    nested.fini_function = fake_noop_fini;
    rosidl_message_type_support_t nested_handle = fake_ts_for(&nested);
    nested_handle.data = nullptr;
    MessageMember member{};
    member.name_ = "child";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.members_ = &nested_handle;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "NoNestedData";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoNestedData", &handle));
}

TEST(ConverterPlans, RefusesABooleanSequenceWithoutAssign)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_BOOLEAN;
    member.is_array_ = true;
    member.is_upper_bound_ = true;
    member.array_size_ = 5;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "NoAssign";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoAssign", &handle));
}

TEST(ConverterPlans, RefusesMissingNestedMembers)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "child";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.members_ = nullptr;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "NoNested";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    EXPECT_FALSE(converter.install_plan_for_test("fake/msg/NoNested", &handle));
}

struct FakeBounded
{
  std::vector<double> values;
};

void fake_bounded_init(void *memory, MessageInitialization)
{
  new (&(static_cast<FakeBounded *>(memory)->values)) std::vector<double>();
}

void fake_bounded_fini(void *memory)
{
  static_cast<FakeBounded *>(memory)->values.~vector();
}

void * fake_bounded_get(void *memory, std::size_t index)
{
  return &(static_cast<FakeBounded *>(memory)->values[index]);
}

void fake_bounded_resize(void *memory, std::size_t size)
{
  static_cast<FakeBounded *>(memory)->values.resize(size);
}

TEST(ConverterSequences, RefusesOverBoundSequences)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_DOUBLE;
    member.is_array_ = true;
    member.is_upper_bound_ = true;
    member.array_size_ = 5;
    member.get_function = fake_bounded_get;
    member.resize_function = fake_bounded_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Bounded";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeBounded);
    members.members_ = &member;
    members.init_function = fake_bounded_init;
    members.fini_function = fake_bounded_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Bounded", &handle));

    std::vector<std::uint8_t> payload{0x06};
    payload.insert(payload.end(), 6 * 8, 0x00);
    std::vector<std::uint8_t> cdr;
    const ConvertResult result =
    converter.to_cdr("fake/msg/Bounded", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
    EXPECT_EQ(result.field, 0u);
}

struct FakeInts
{
  std::vector<std::int32_t> values;
};

std::vector<std::size_t> resized_int_counts;

void fake_ints_init(void *memory, MessageInitialization)
{
  new (&(static_cast<FakeInts *>(memory)->values)) std::vector<std::int32_t>();
  resized_int_counts.clear();
}

void fake_ints_fini(void *memory)
{
  static_cast<FakeInts *>(memory)->values.~vector();
}

void * fake_ints_get(void *memory, std::size_t index)
{
  return &(static_cast<FakeInts *>(memory)->values[index]);
}

void fake_ints_resize(void *memory, std::size_t size)
{
  static_cast<FakeInts *>(memory)->values.resize(size);
  resized_int_counts.push_back(size);
}

TEST(ConverterSequences, RefusesInt32CountBeyondRemainingPayload)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_INT32;
    member.is_array_ = true;
    member.get_function = fake_ints_get;
    member.resize_function = fake_ints_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Ints";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeInts);
    members.members_ = &member;
    members.init_function = fake_ints_init;
    members.fini_function = fake_ints_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Ints", &handle));

    std::vector<std::uint8_t> payload{0xFFu, 0xFFu, 0x03u};
    payload.insert(payload.end(), 7, 0x00);
    ASSERT_EQ(payload.size(), 10u);
    std::vector<std::uint8_t> cdr;
    const ConvertResult result =
    converter.to_cdr("fake/msg/Ints", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(resized_int_counts.empty()) << "resized to a count the payload cannot hold";
}

struct FakeSeqInner
{
  std::int32_t x;
};

struct FakeNestedSeq
{
  std::vector<FakeSeqInner> items;
};

std::vector<std::size_t> resized_nested_counts;

void fake_nested_init(void *memory, MessageInitialization)
{
  new (&(static_cast<FakeNestedSeq *>(memory)->items)) std::vector<FakeSeqInner>();
  resized_nested_counts.clear();
}

void fake_nested_fini(void *memory)
{
  static_cast<FakeNestedSeq *>(memory)->items.~vector();
}

void * fake_nested_get(void *memory, std::size_t index)
{
  return &(static_cast<FakeNestedSeq *>(memory)->items[index]);
}

void fake_nested_resize(void *memory, std::size_t size)
{
  static_cast<FakeNestedSeq *>(memory)->items.resize(size);
  resized_nested_counts.push_back(size);
}

TEST(ConverterSequences, RefusesNestedCountBeyondRemainingPayload)
{
    Converter converter;
    MessageMember element{};
    element.name_ = "x";
    element.type_id_ = ROS_TYPE_INT32;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "SeqInner";
    inner.member_count_ = 1;
    inner.size_of_ = sizeof(FakeSeqInner);
    inner.members_ = &element;
    const rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.members_ = &inner_handle;
    member.get_function = fake_nested_get;
    member.resize_function = fake_nested_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "NestedSeq";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeNestedSeq);
    members.members_ = &member;
    members.init_function = fake_nested_init;
    members.fini_function = fake_nested_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/NestedSeq2", &handle));

    std::vector<std::uint8_t> payload{0xFFu, 0xFFu, 0x03u};
    payload.insert(payload.end(), 7, 0x00);
    ASSERT_EQ(payload.size(), 10u);
    std::vector<std::uint8_t> cdr;
    const ConvertResult result =
    converter.to_cdr("fake/msg/NestedSeq2", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(resized_nested_counts.empty()) << "resized to a count the payload cannot hold";
}

struct FakeArrayInner
{
  std::uint64_t wide;
  std::vector<std::int32_t> values;
  std::uint16_t fixed[3];
};

struct FakeArraySeq
{
  std::vector<FakeArrayInner> items;
};

std::vector<std::size_t> resized_array_counts;

void fake_array_init(void *memory, MessageInitialization)
{
  new (&(static_cast<FakeArraySeq *>(memory)->items)) std::vector<FakeArrayInner>();
  resized_array_counts.clear();
}

void fake_array_fini(void *memory)
{
  static_cast<FakeArraySeq *>(memory)->items.~vector();
}

void * fake_array_get(void *memory, std::size_t index)
{
  return &(static_cast<FakeArraySeq *>(memory)->items[index]);
}

void fake_array_resize(void *memory, std::size_t size)
{
  static_cast<FakeArraySeq *>(memory)->items.resize(size);
  resized_array_counts.push_back(size);
}

void * fake_member_get(void *memory, std::size_t)
{
  return memory;
}

void fake_member_resize(void *, std::size_t)
{
}

TEST(ConverterSequences, RefusesNestedWithArrayFieldsBeyondRemainingPayload)
{
    Converter converter;
    MessageMember seq{};
    seq.name_ = "values";
    seq.type_id_ = ROS_TYPE_INT32;
    seq.is_array_ = true;
    seq.get_function = fake_member_get;
    seq.resize_function = fake_member_resize;
    MessageMember fixed{};
    fixed.name_ = "fixed";
    fixed.type_id_ = ROS_TYPE_UINT16;
    fixed.is_array_ = true;
    fixed.array_size_ = 3;
    fixed.get_function = fake_member_get;
    MessageMember wide{};
    wide.name_ = "wide";
    wide.type_id_ = ROS_TYPE_UINT64;
    MessageMember empty_fixed{};
    empty_fixed.name_ = "empty_fixed";
    empty_fixed.type_id_ = ROS_TYPE_UINT8;
    empty_fixed.is_array_ = true;
    empty_fixed.array_size_ = 0;
    empty_fixed.get_function = fake_member_get;
    MessageMember inner_fields[4];
    inner_fields[0] = seq;
    inner_fields[1] = fixed;
    inner_fields[2] = wide;
    inner_fields[3] = empty_fixed;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "ArrayInner";
    inner.member_count_ = 4;
    inner.size_of_ = sizeof(FakeArrayInner);
    inner.members_ = inner_fields;
    const rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.members_ = &inner_handle;
    member.get_function = fake_array_get;
    member.resize_function = fake_array_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "ArraySeq";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeArraySeq);
    members.members_ = &member;
    members.init_function = fake_array_init;
    members.fini_function = fake_array_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/ArraySeq", &handle));

    std::vector<std::uint8_t> payload{0xFFu, 0xFFu, 0x03u};
    payload.insert(payload.end(), 7, 0x00);
    ASSERT_EQ(payload.size(), 10u);
    std::vector<std::uint8_t> cdr;
    const ConvertResult result =
    converter.to_cdr("fake/msg/ArraySeq", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(resized_array_counts.empty()) << "resized to a count the payload cannot hold";
}

TEST(ConverterSequences, RefusesASaturatingNestedCount)
{
    Converter converter;
    MessageMember leaf{};
    leaf.name_ = "data";
    leaf.type_id_ = ROS_TYPE_UINT64;
    leaf.is_array_ = true;
    leaf.array_size_ = 0xFFFFFFFFu;
    leaf.get_function = fake_member_get;
    MessageMembers level_a{};
    level_a.message_namespace_ = "fake";
    level_a.message_name_ = "LevelA";
    level_a.member_count_ = 1;
    level_a.size_of_ = 1;
    level_a.members_ = &leaf;
    const rosidl_message_type_support_t a_handle = fake_ts_for(&level_a);
    MessageMember mid_field{};
    mid_field.name_ = "items";
    mid_field.type_id_ = ROS_TYPE_MESSAGE;
    mid_field.is_array_ = true;
    mid_field.array_size_ = 0xFFFFFFFFu;
    mid_field.members_ = &a_handle;
    mid_field.get_function = fake_member_get;
    MessageMembers level_b{};
    level_b.message_namespace_ = "fake";
    level_b.message_name_ = "LevelB";
    level_b.member_count_ = 1;
    level_b.size_of_ = 1;
    level_b.members_ = &mid_field;
    const rosidl_message_type_support_t b_handle = fake_ts_for(&level_b);
    MessageMember huge{};
    huge.name_ = "huge";
    huge.type_id_ = ROS_TYPE_MESSAGE;
    huge.is_array_ = true;
    huge.array_size_ = 0xFFFFFFFFu;
    huge.members_ = &b_handle;
    huge.get_function = fake_member_get;
    MessageMember tail{};
    tail.name_ = "tail";
    tail.type_id_ = ROS_TYPE_UINT8;
    MessageMember top_fields[2];
    top_fields[0] = huge;
    top_fields[1] = tail;
    MessageMembers top_inner{};
    top_inner.message_namespace_ = "fake";
    top_inner.message_name_ = "HugeInner";
    top_inner.member_count_ = 2;
    top_inner.size_of_ = 1;
    top_inner.members_ = top_fields;
    const rosidl_message_type_support_t top_handle = fake_ts_for(&top_inner);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.members_ = &top_handle;
    member.get_function = fake_array_get;
    member.resize_function = fake_array_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "HugeSeq";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeArraySeq);
    members.members_ = &member;
    members.init_function = fake_array_init;
    members.fini_function = fake_array_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/HugeSeq", &handle));

    std::vector<std::uint8_t> payload{0xFFu, 0xFFu, 0x03u};
    payload.insert(payload.end(), 7, 0x00);
    std::vector<std::uint8_t> cdr;
    const ConvertResult result =
    converter.to_cdr("fake/msg/HugeSeq", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(resized_array_counts.empty()) << "resized to a count the payload cannot hold";
}

struct FakeStrInner
{
  std::string name;
};

struct FakeStrSeq
{
  std::vector<FakeStrInner> items;
};

void fake_str_init(void *memory, MessageInitialization)
{
  new (&(static_cast<FakeStrSeq *>(memory)->items)) std::vector<FakeStrInner>();
}

void fake_str_fini(void *memory)
{
  static_cast<FakeStrSeq *>(memory)->items.~vector();
}

void * fake_str_get(void *memory, std::size_t index)
{
  return &(static_cast<FakeStrSeq *>(memory)->items[index]);
}

void fake_str_resize(void *memory, std::size_t size)
{
  static_cast<FakeStrSeq *>(memory)->items.resize(size);
}

std::vector<std::size_t> resized_empty_counts;

void * fake_empty_seq_get(void *memory, std::size_t)
{
  return memory;
}

void fake_empty_seq_resize(void *, std::size_t size)
{
  resized_empty_counts.push_back(size);
}

void fake_empty_init(void *, MessageInitialization)
{
  resized_empty_counts.clear();
}

TEST(ConverterSequences, CapsAnEmptyNestedSequenceAtItsBound)
{
    Converter converter;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "Empty";
    inner.member_count_ = 0;
    inner.size_of_ = 1;
    const rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.is_upper_bound_ = true;
    member.array_size_ = 2;
    member.members_ = &inner_handle;
    member.get_function = fake_empty_seq_get;
    member.resize_function = fake_empty_seq_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "BoundedEmptySeq";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_empty_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/BoundedEmptySeq", &handle));

    std::vector<std::uint8_t> cdr;
    const std::vector<std::uint8_t> payload{0x03};
    const ConvertResult result =
    converter.to_cdr("fake/msg/BoundedEmptySeq", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(resized_empty_counts.empty());
}

TEST(ConverterSequences, ResizesAnUnboundedEmptyNestedSequence)
{
    Converter converter;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "Empty";
    inner.member_count_ = 0;
    inner.size_of_ = 1;
    const rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.members_ = &inner_handle;
    member.get_function = fake_empty_seq_get;
    member.resize_function = fake_empty_seq_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "EmptySeq";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_empty_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/EmptySeq", &handle));

    std::vector<std::uint8_t> cdr;
    const std::vector<std::uint8_t> payload{0x03};
    const ConvertResult result =
    converter.to_cdr("fake/msg/EmptySeq", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
    EXPECT_EQ(result.field, 0xFFu);
    EXPECT_EQ(resized_empty_counts, std::vector<std::size_t>{3});
}

TEST(ConverterSequences, NumbersNestedStringElementsDynamically)
{
    Converter converter;
    MessageMember element{};
    element.name_ = "name";
    element.type_id_ = ROS_TYPE_STRING;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "StrInner";
    inner.member_count_ = 1;
    inner.size_of_ = sizeof(FakeStrInner);
    inner.members_ = &element;
    const rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.members_ = &inner_handle;
    member.get_function = fake_str_get;
    member.resize_function = fake_str_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "StrSeq";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeStrSeq);
    members.members_ = &member;
    members.init_function = fake_str_init;
    members.fini_function = fake_str_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/StrSeq", &handle));

    std::vector<std::uint8_t> cdr;
    const auto convert = [&](const std::vector<std::uint8_t> & payload) {
      return converter.to_cdr("fake/msg/StrSeq", false, payload.data(), payload.size(), cdr);
    };
    ConvertResult result = convert({0x01, 0x03, 'a'});
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 1u);
    result = convert({0x02, 0x01, 'a', 0x03, 'b'});
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 2u);
}

TEST(ConverterSequences, ConvertsMessagesPastTheInitialBuffer)
{
  // A CDR larger than the initial serialize buffer reallocates mid-write,
  // leaving garbage padding unless the grown buffer is zeroed again.
    Converter converter;
    sensor_msgs::msg::JointState msg;
    msg.name = {std::string(5000, 'a')};

    std::vector<std::uint8_t> payload(9, 0x00);
    payload.insert(payload.end(), {0x01, 0x88, 0x27});
    payload.insert(payload.end(), 5000, 'a');
    payload.insert(payload.end(), {0x00, 0x00, 0x00});

    std::vector<std::uint8_t> first;
    ConvertResult result =
    converter.to_cdr("sensor_msgs/msg/JointState", false, payload.data(), payload.size(), first);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << "field " << static_cast<int>(result.field);
    std::vector<std::uint8_t> second;
    result = converter.to_cdr("sensor_msgs/msg/JointState", false, payload.data(), payload.size(),
          second);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << "field " << static_cast<int>(result.field);
    EXPECT_EQ(first, second);
    if (first != serialize_ref(msg) || second != serialize_ref(msg)) {
    ADD_FAILURE() << "CDR differs from rclcpp serialization";
    }
}

TEST(ConverterPlans, RefusesConversionWithoutAMiddlewareHandle)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_DOUBLE;
    member.is_array_ = true;
    member.is_upper_bound_ = true;
    member.array_size_ = 5;
    member.get_function = fake_bounded_get;
    member.resize_function = fake_bounded_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Bounded";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeBounded);
    members.members_ = &member;
    members.init_function = fake_bounded_init;
    members.fini_function = fake_bounded_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/BoundedEmpty", &handle));

    std::vector<std::uint8_t> cdr;
    const std::vector<std::uint8_t> payload{0x00};
    const ConvertResult result =
    converter.to_cdr("fake/msg/BoundedEmpty", false, payload.data(), payload.size(), cdr);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
    EXPECT_EQ(result.field, 0xFFu);
}

struct FakeInner
{
  std::uint8_t x;
};

struct FakeOuter
{
  FakeInner items[2];
  std::uint8_t after;
};

void * fake_outer_get(void *memory, std::size_t index)
{
  return &(static_cast<FakeOuter *>(memory)->items[index]);
}

TEST(ConverterFieldPath, PassesThroughFixedNestedArrays)
{
    Converter converter;
    MessageMember element{};
    element.name_ = "x";
    element.type_id_ = ROS_TYPE_UINT8;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "Inner";
    inner.member_count_ = 1;
    inner.size_of_ = sizeof(FakeInner);
    inner.members_ = &element;
    const rosidl_message_type_support_t inner_handle = fake_ts_for(&inner);
    MessageMember items{};
    items.name_ = "items";
    items.type_id_ = ROS_TYPE_MESSAGE;
    items.is_array_ = true;
    items.array_size_ = 2;
    items.members_ = &inner_handle;
    items.get_function = fake_outer_get;
    MessageMember after{};
    after.name_ = "after";
    after.type_id_ = ROS_TYPE_UINT8;
    MessageMember outer[2];
    outer[0] = items;
    outer[1] = after;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Outer";
    members.member_count_ = 2;
    members.size_of_ = sizeof(FakeOuter);
    members.members_ = outer;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Outer", &handle));
    EXPECT_EQ(converter.field_path("fake/msg/Outer", 0), "items");
    EXPECT_EQ(converter.field_path("fake/msg/Outer", 1), "items.x");
    EXPECT_EQ(converter.field_path("fake/msg/Outer", 2), "items.x");
    EXPECT_EQ(converter.field_path("fake/msg/Outer", 3), "after");
    EXPECT_EQ(converter.field_path("fake/msg/Outer", 4), "");
}

void fake_noop_resize(void *, std::size_t)
{
}

TEST(ConverterFieldPath, AdmitsUnknownPathsPastSequences)
{
  // The reviewer's repro shape: a nested-message sequence followed by a
  // sibling. The sibling's index depends on the runtime count, so the
  // type alone cannot name it: an empty path is honest, while the
  // array's child path would be confidently wrong.
    Converter converter;
    MessageMember name{};
    name.name_ = "name";
    name.type_id_ = ROS_TYPE_STRING;
    MessageMembers field_inner{};
    field_inner.message_namespace_ = "fake";
    field_inner.message_name_ = "Field";
    field_inner.member_count_ = 1;
    field_inner.size_of_ = sizeof(std::string);
    field_inner.members_ = &name;
    const rosidl_message_type_support_t field_handle = fake_ts_for(&field_inner);
    MessageMember fields{};
    fields.name_ = "fields";
    fields.type_id_ = ROS_TYPE_MESSAGE;
    fields.is_array_ = true;
    fields.is_upper_bound_ = true;
    fields.members_ = &field_handle;
    fields.get_function = fake_outer_get;
    fields.resize_function = fake_noop_resize;
    MessageMember sibling{};
    sibling.name_ = "is_bigendian";
    sibling.type_id_ = ROS_TYPE_BOOLEAN;
    MessageMember top[2];
    top[0] = fields;
    top[1] = sibling;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Cloud";
    members.member_count_ = 2;
    members.size_of_ = 2 * sizeof(void *);
    members.members_ = top;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Cloud", &handle));
    EXPECT_EQ(converter.field_path("fake/msg/Cloud", 0), "fields");
    EXPECT_EQ(converter.field_path("fake/msg/Cloud", 1), "");
    EXPECT_EQ(converter.field_path("fake/msg/Cloud", 5), "");
}

TEST(ConverterFieldPath, AdmitsUnknownPathsPastNestedSequences)
{
  // A sequence nested in a submessage: indices inside it and the
  // siblings after it in every enclosing level depend on its runtime
  // count. Unknown propagates all the way out instead of misaligning
  // the outer walk.
    Converter converter;
    MessageMember element{};
    element.name_ = "x";
    element.type_id_ = ROS_TYPE_UINT8;
    MessageMembers inner{};
    inner.message_namespace_ = "fake";
    inner.message_name_ = "Inner";
    inner.member_count_ = 1;
    inner.size_of_ = 1;
    inner.members_ = &element;
    const rosidl_message_type_support_t element_handle = fake_ts_for(&inner);
    MessageMember items{};
    items.name_ = "items";
    items.type_id_ = ROS_TYPE_MESSAGE;
    items.is_array_ = true;
    items.is_upper_bound_ = true;
    items.members_ = &element_handle;
    items.get_function = fake_outer_get;
    items.resize_function = fake_noop_resize;
    MessageMember tail{};
    tail.name_ = "tail";
    tail.type_id_ = ROS_TYPE_UINT8;
    MessageMember sub[2];
    sub[0] = items;
    sub[1] = tail;
    MessageMembers sub_members{};
    sub_members.message_namespace_ = "fake";
    sub_members.message_name_ = "Sub";
    sub_members.member_count_ = 2;
    sub_members.size_of_ = 2;
    sub_members.members_ = sub;
    const rosidl_message_type_support_t sub_handle = fake_ts_for(&sub_members);
    MessageMember inner_field{};
    inner_field.name_ = "inner";
    inner_field.type_id_ = ROS_TYPE_MESSAGE;
    inner_field.members_ = &sub_handle;
    MessageMember after{};
    after.name_ = "after";
    after.type_id_ = ROS_TYPE_UINT8;
    MessageMember top[2];
    top[0] = inner_field;
    top[1] = after;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Outer";
    members.member_count_ = 2;
    members.size_of_ = 3;
    members.members_ = top;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/NestedSeq", &handle));
    EXPECT_EQ(converter.field_path("fake/msg/NestedSeq", 0), "inner");
    EXPECT_EQ(converter.field_path("fake/msg/NestedSeq", 1), "inner.items");
    EXPECT_EQ(converter.field_path("fake/msg/NestedSeq", 2), "");
    EXPECT_EQ(converter.field_path("fake/msg/NestedSeq", 3), "");
}

struct FakeBools
{
  std::vector<bool> values;
};

// The values the boolean assign callback receives, in order, and the sizes
// the resize callback receives, in order. The message storage itself lives
// inside the converter, so the test observes the callbacks instead. Sizes
// pin the runtime count: resizing to the bound would record 5 below.
std::vector<std::pair<std::size_t, bool>> assigned_bools;
std::vector<std::size_t> resized_bool_counts;

void fake_bools_init(void *memory, MessageInitialization)
{
  new (&(static_cast<FakeBools *>(memory)->values)) std::vector<bool>();
  assigned_bools.clear();
  resized_bool_counts.clear();
}

void fake_bools_fini(void *memory)
{
  static_cast<FakeBools *>(memory)->values.~vector();
}

void fake_bools_assign(void *memory, std::size_t index, const void *value)
{
  static_cast<FakeBools *>(memory)->values[index] = *static_cast<const bool *>(value);
  assigned_bools.emplace_back(index, *static_cast<const bool *>(value));
}

void fake_bools_resize(void *memory, std::size_t size)
{
  static_cast<FakeBools *>(memory)->values.resize(size);
  resized_bool_counts.push_back(size);
}

TEST(ConverterSequences, ConvertsBooleanSequencesThroughAssign)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "data";
    member.type_id_ = ROS_TYPE_BOOLEAN;
    member.is_array_ = true;
    member.is_upper_bound_ = true;
    member.array_size_ = 5;
    member.assign_function = fake_bools_assign;
    member.resize_function = fake_bools_resize;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Bools";
    members.member_count_ = 1;
    members.size_of_ = sizeof(FakeBools);
    members.members_ = &member;
    members.init_function = fake_bools_init;
    members.fini_function = fake_bools_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Bools", &handle));

    std::vector<std::uint8_t> cdr;
    ConvertResult result =
    converter.to_cdr("fake/msg/Bools", false, std::vector<std::uint8_t>{0x01, 0x01}.data(), 2, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
    EXPECT_EQ(result.field, 0xFFu);
    const std::vector<std::pair<std::size_t, bool>> want_assigned{{0, true}};
    EXPECT_EQ(assigned_bools, want_assigned);
    EXPECT_EQ(resized_bool_counts, std::vector<std::size_t>{1});

    result = converter.to_cdr("fake/msg/Bools", false, std::vector<std::uint8_t>{0x02}.data(), 1,
          cdr);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(resized_bool_counts.empty());

    result = converter.to_cdr("fake/msg/Bools", false, std::vector<std::uint8_t>{0x01, 0x02}.data(),
          2, cdr);
    EXPECT_EQ(result.fail, ConvertFail::kBadBool);
    EXPECT_EQ(result.field, 0u);
    EXPECT_EQ(resized_bool_counts, std::vector<std::size_t>{1});
}

void * fake_empty_get(void * /*memory*/, std::size_t /*index*/)
{
  return nullptr;
}

TEST(ConverterFieldPath, StopsAtEmptyNestedArrays)
{
    Converter converter;
    MessageMembers empty{};
    empty.message_namespace_ = "fake";
    empty.message_name_ = "Empty";
    empty.member_count_ = 0;
    empty.size_of_ = 1;
    const rosidl_message_type_support_t empty_handle = fake_ts_for(&empty);
    MessageMember member{};
    member.name_ = "items";
    member.type_id_ = ROS_TYPE_MESSAGE;
    member.is_array_ = true;
    member.array_size_ = 2;
    member.members_ = &empty_handle;
    member.get_function = fake_empty_get;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "EmptyArr";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/EmptyArr", &handle));
    EXPECT_EQ(converter.field_path("fake/msg/EmptyArr", 0), "items");
    EXPECT_EQ(converter.field_path("fake/msg/EmptyArr", 1), "");
}

// rosidl renders an empty message with one uint8 padding member; the wire
// has no such byte (spec [ENC-1]), so the converter skips it both ways.
TEST(ConverterPlans, SkipsTheRosidlPaddingMember)
{
    Converter converter;
    MessageMember member{};
    member.name_ = "structure_needs_at_least_one_member";
    member.type_id_ = ROS_TYPE_UINT8;
    MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "Padded";
    members.member_count_ = 1;
    members.size_of_ = 1;
    members.members_ = &member;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/Padded", &handle));
    const std::uint8_t empty[1] = {0u};
    std::uint8_t storage = 0xA5u;
    const ConvertResult unpacked =
    converter.unpack_to_struct("fake/msg/Padded", false, empty, 0, &storage);
    EXPECT_EQ(unpacked.fail, ConvertFail::kNone);
    std::vector<std::uint8_t> packed;
    const ConvertResult packed_result =
    converter.pack_from_struct("fake/msg/Padded", false, &storage, packed);
    EXPECT_EQ(packed_result.fail, ConvertFail::kNone);
    EXPECT_TRUE(packed.empty());
}
TEST(ConverterRoundTrip, PackedToCdrToPackedReturnsTheOriginal)
{
    Converter converter;
    std::vector<std::filesystem::path> files;
    for (const auto & entry : std::filesystem::directory_iterator(R2S_MESSAGES_VECTOR_DIR)) {
    if (entry.path().extension() == ".yaml") {
      files.push_back(entry.path());
    }
    }
    std::sort(files.begin(), files.end());
    ASSERT_FALSE(files.empty()) << "no message vectors found";

    for (const auto & file : files) {
    const YAML::Node node = YAML::LoadFile(file);
    const std::string name = node["name"].as<std::string>();
    const std::string type = node["type"].as<std::string>();
    if (type != "std_msgs/msg/Float32" && type != "geometry_msgs/msg/Twist") {
      continue;
    }
    SCOPED_TRACE(name);
    const bool narrow = node["profile"]["narrow_float64"].as<bool>();
    const std::vector<std::uint8_t> payload = bytes_of(node["payload"].as<std::string>());
    std::vector<std::uint8_t> cdr;
    const ConvertResult forward = converter.to_cdr(type, narrow, payload.data(), payload.size(),
            cdr);
    ASSERT_EQ(forward.fail, ConvertFail::kNone);
    std::vector<std::uint8_t> packed;
    const ConvertResult back = converter.from_cdr(type, narrow, cdr.data(), cdr.size(), packed);
    ASSERT_EQ(back.fail, ConvertFail::kNone) << "field " << static_cast<int>(back.field);
    if (packed != payload) {
      ADD_FAILURE() << "round trip differs\n got: " << hex_of(packed) << "\nwant: " <<
        hex_of(payload);
    }
    }
}

TEST(ConverterFromCdr, RejectsAnEmptyMessage)
{
    Converter converter;
    std::vector<std::uint8_t> packed;
    const ConvertResult result = converter.from_cdr("std_msgs/msg/Float32", false, nullptr, 0u,
          packed);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
}

TEST(ConverterFromCdr, RejectsANulInAString)
{
    Converter converter;
  // CDR encapsulation, a length of 3, and "a" plus NUL plus "b".
    const std::vector<std::uint8_t> cdr{0x00, 0x01, 0x00, 0x00, 0x03, 0x00,
    0x00, 0x00, 0x61, 0x00, 0x62, 0x00};
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("std_msgs/msg/String", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kNulInString);
    EXPECT_EQ(result.field, 0u);
    EXPECT_EQ(converter.field_path("std_msgs/msg/String", 0u), "data");
}

TEST(ConverterFromCdr, RejectsAnUnreadableMessage)
{
    Converter converter;
    const std::vector<std::uint8_t> cdr{0x00};
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("std_msgs/msg/Float32", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
}
TEST(ConverterFromCdr, ConvertsScalarsAndStrings)
{
    Converter converter;
    const auto expect = [&converter](const std::string & type,
    const std::vector<std::uint8_t> & cdr,
    const std::vector<std::uint8_t> & want) {
      SCOPED_TRACE(type);
      std::vector<std::uint8_t> packed;
      const ConvertResult result = converter.from_cdr(type, false, cdr.data(), cdr.size(), packed);
      EXPECT_EQ(result.fail, ConvertFail::kNone);
      EXPECT_EQ(packed, want);
    };
    std_msgs::msg::String text;
    text.data = "hi";
    expect("std_msgs/msg/String", serialize_ref(text), {0x02, 0x68, 0x69});
    std_msgs::msg::UInt64 wide;
    wide.data = 0x0102030405060708ull;
    expect("std_msgs/msg/UInt64", serialize_ref(wide),
    {0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01});
    std_msgs::msg::UInt16 narrow16;
    narrow16.data = 0x0102;
    expect("std_msgs/msg/UInt16", serialize_ref(narrow16), {0x02, 0x01});
    std_msgs::msg::Int32 signed32;
    signed32.data = -2;
    expect("std_msgs/msg/Int32", serialize_ref(signed32), {0xFE, 0xFF, 0xFF, 0xFF});
    std_msgs::msg::Float32 single;
    single.data = 1.5F;
    expect("std_msgs/msg/Float32", serialize_ref(single), {0x00, 0x00, 0xC0, 0x3F});
    std_msgs::msg::Bool flag;
    flag.data = true;
    expect("std_msgs/msg/Bool", serialize_ref(flag), {0x01});
    flag.data = false;
    expect("std_msgs/msg/Bool", serialize_ref(flag), {0x00});
}

TEST(ConverterFromCdr, ConvertsBooleanSequences)
{
    Converter converter;
    rcl_interfaces::msg::ParameterValue param;
    param.type = 1;
    param.bool_value = true;
    param.integer_value = -1;
    param.double_value = 1.5;
    param.string_value = "s";
    param.byte_array_value = {0xAA};
    param.bool_array_value = {true, false};
    param.integer_array_value = {7};
    param.double_array_value = {0.5};
    param.string_array_value = {"x"};
    const std::vector<std::uint8_t> cdr = serialize_ref(param);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("rcl_interfaces/msg/ParameterValue", false, cdr.data(), cdr.size(), packed);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << "field " << static_cast<int>(result.field);
    const std::vector<std::uint8_t> want{
    0x01, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xF8, 0x3F, 0x01, 0x73, 0x01, 0xAA, 0x02, 0x01, 0x00, 0x01, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE0, 0x3F, 0x01, 0x01, 0x78};
    EXPECT_EQ(packed, want);
}

TEST(ConverterFromCdr, EncodesMultiByteVarints)
{
    Converter converter;
    std_msgs::msg::String text;
    text.data = std::string(200, 'y');
    const std::vector<std::uint8_t> cdr = serialize_ref(text);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("std_msgs/msg/String", false, cdr.data(), cdr.size(), packed);
    ASSERT_EQ(result.fail, ConvertFail::kNone);
    ASSERT_EQ(packed.size(), 202u);
    EXPECT_EQ(packed[0], 0xC8u);
    EXPECT_EQ(packed[1], 0x01u);
    EXPECT_EQ(std::vector<std::uint8_t>(packed.begin() + 2u, packed.end()),
              std::vector<std::uint8_t>(200u, 'y'));
}

TEST(ConverterFromCdr, RejectsAnOverlongElement)
{
    Converter converter;
    sensor_msgs::msg::JointState state;
    state.name = {std::string(70000, 'y')};
    const std::vector<std::uint8_t> cdr = serialize_ref(state);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("sensor_msgs/msg/JointState", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
    EXPECT_EQ(result.field, 5u) << "the name field in depth-first order";
    EXPECT_TRUE(packed.empty()) << "no partial payload escapes";
}

TEST(ConverterFromCdr, ConvertsPoseArray)
{
    Converter converter;
    geometry_msgs::msg::PoseArray msg;
    msg.poses.resize(1);
    msg.poses[0].position.x = 1.0;
    msg.poses[0].position.y = 2.0;
    msg.poses[0].position.z = 3.0;
    msg.poses[0].orientation.x = 4.0;
    msg.poses[0].orientation.y = 5.0;
    msg.poses[0].orientation.z = 6.0;
    msg.poses[0].orientation.w = 7.0;
    const std::vector<std::uint8_t> cdr = serialize_ref(msg);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("geometry_msgs/msg/PoseArray", false, cdr.data(), cdr.size(), packed);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << "field " << static_cast<int>(result.field);
    ASSERT_EQ(packed.size(), 66u);
    std::vector<std::uint8_t> want(9, 0x00);
    want.push_back(0x01);
    for (double value : {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0}) {
    const std::vector<std::uint8_t> raw = le_double(value);
    want.insert(want.end(), raw.begin(), raw.end());
    }
    if (packed != want) {
    ADD_FAILURE() << "packed differs\n got: " << hex_of(packed) << "\nwant: " << hex_of(want);
    }
}

TEST(ConverterFromCdr, RefusesAnOverlongSequence)
{
    Converter converter;
    sensor_msgs::msg::JointState state;
    state.position.assign(70000u, 0.0);
    const std::vector<std::uint8_t> cdr = serialize_ref(state);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("sensor_msgs/msg/JointState", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
    EXPECT_EQ(result.field, 6u) << "the position field in depth-first order";
}

TEST(ConverterFromCdr, RefusesAnOverlongNestedString)
{
    Converter converter;
    sensor_msgs::msg::NavSatFix fix;
    fix.header.frame_id = std::string(70000, 'z');
    const std::vector<std::uint8_t> cdr = serialize_ref(fix);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("sensor_msgs/msg/NavSatFix", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
    EXPECT_EQ(result.field, 4u) << "the frame_id field in depth-first order";
    EXPECT_TRUE(packed.empty()) << "no partial payload escapes";
}

TEST(ConverterFromCdr, RejectsAnUnknownType)
{
    Converter converter;
    std::vector<std::uint8_t> packed;
    const std::vector<std::uint8_t> cdr{0x00};
    const ConvertResult result = converter.from_cdr("nope/msg/Nope", false, cdr.data(), cdr.size(),
          packed);
    EXPECT_EQ(result.fail, ConvertFail::kUnknownType);
}

TEST(ConverterFromCdr, RefusesAPlanWithoutAMiddlewareHandle)
{
    Converter converter;
    static MessageMembers members{};
    members.message_namespace_ = "fake";
    members.message_name_ = "NoMw";
    members.member_count_ = 0;
    members.size_of_ = 1;
    members.init_function = fake_noop_init;
    members.fini_function = fake_noop_fini;
    static const rosidl_message_type_support_t handle = fake_ts_for(&members);
    ASSERT_TRUE(converter.install_plan_for_test("fake/msg/NoMw", &handle));
    std::vector<std::uint8_t> packed;
    const std::vector<std::uint8_t> cdr{0x00, 0x01, 0x00, 0x00};
    EXPECT_EQ(converter.from_cdr("fake/msg/NoMw", false, cdr.data(), cdr.size(), packed).fail,
              ConvertFail::kUnsupportedField);
}

TEST(ConverterFromCdr, ConvertsJointState)
{
    Converter converter;
    sensor_msgs::msg::JointState state;
    state.header.stamp.sec = 1;
    state.header.stamp.nanosec = 2;
    state.header.frame_id = "f";
    state.name = {"ab"};
    state.position = {1.0};
    const std::vector<std::uint8_t> cdr = serialize_ref(state);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("sensor_msgs/msg/JointState", false, cdr.data(), cdr.size(), packed);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << "field " << static_cast<int>(result.field);
    const std::vector<std::uint8_t> want{0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x01,
    0x66, 0x01, 0x02, 0x61, 0x62, 0x01, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0xF0, 0x3F, 0x00, 0x00};
    EXPECT_EQ(packed, want);
}

TEST(ConverterFromCdr, RoundTripsImuBothWidths)
{
    Converter converter;
    sensor_msgs::msg::Imu imu;
    imu.header.frame_id = "imu";
    imu.angular_velocity.x = 1.0;
    imu.linear_acceleration.z = -2.0;
    const std::vector<std::uint8_t> cdr = serialize_ref(imu);
    for (const bool narrow : {false, true}) {
    SCOPED_TRACE(narrow ? "narrow" : "full");
    std::vector<std::uint8_t> packed;
    const ConvertResult back =
      converter.from_cdr("sensor_msgs/msg/Imu", narrow, cdr.data(), cdr.size(), packed);
    ASSERT_EQ(back.fail, ConvertFail::kNone) << "field " << static_cast<int>(back.field);
    std::vector<std::uint8_t> again;
    const ConvertResult forth =
      converter.to_cdr("sensor_msgs/msg/Imu", narrow, packed.data(), packed.size(), again);
    ASSERT_EQ(forth.fail, ConvertFail::kNone);
    EXPECT_EQ(again, cdr) << "the packed form converts back byte-identically";
    }
    std::vector<std::uint8_t> full;
    ASSERT_EQ(converter.from_cdr("sensor_msgs/msg/Imu", false, cdr.data(), cdr.size(), full).fail,
              ConvertFail::kNone);
    std::vector<std::uint8_t> slim;
    ASSERT_EQ(converter.from_cdr("sensor_msgs/msg/Imu", true, cdr.data(), cdr.size(), slim).fail,
              ConvertFail::kNone);
    EXPECT_LT(slim.size(), full.size()) << "narrow packs every float64 in four bytes";
}

TEST(ConverterFromCdr, RefusesAnOverlongString)
{
    Converter converter;
    std_msgs::msg::String text;
    text.data = std::string(70000, 'x');
    const std::vector<std::uint8_t> cdr = serialize_ref(text);
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.from_cdr("std_msgs/msg/String", false, cdr.data(), cdr.size(), packed);
    EXPECT_EQ(result.fail, ConvertFail::kOverBound);
    EXPECT_EQ(result.field, 0u);
    EXPECT_TRUE(packed.empty()) << "no partial payload escapes";
}

TEST(ConverterGuards, RefusesUnpackWithoutStorage)
{
    Converter converter;
    const std::uint8_t empty[1] = {0u};
    const ConvertResult result =
    converter.unpack_to_struct("std_msgs/msg/Bool", false, empty, 0, nullptr);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
}

TEST(ConverterGuards, RefusesUnpackOfUnknownType)
{
    Converter converter;
    std_msgs::msg::Bool flag;
    const std::uint8_t empty[1] = {0u};
    const ConvertResult result =
    converter.unpack_to_struct("nope/msg/Nope", false, empty, 0, &flag);
    EXPECT_EQ(result.fail, ConvertFail::kUnknownType);
}

TEST(ConverterGuards, ReportsTruncatedUnpack)
{
    Converter converter;
    std_msgs::msg::Bool flag;
    const ConvertResult result =
    converter.unpack_to_struct("std_msgs/msg/Bool", false, nullptr, 0, &flag);
    EXPECT_EQ(result.fail, ConvertFail::kTruncated);
}

TEST(ConverterGuards, RefusesPackWithoutStorage)
{
    Converter converter;
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.pack_from_struct("std_msgs/msg/Bool", false, nullptr, packed);
    EXPECT_EQ(result.fail, ConvertFail::kUnsupportedField);
    EXPECT_TRUE(packed.empty());
}

TEST(ConverterGuards, RefusesPackOfUnknownType)
{
    Converter converter;
    std_msgs::msg::Bool flag;
    flag.data = true;
    std::vector<std::uint8_t> packed;
    const ConvertResult result =
    converter.pack_from_struct("nope/msg/Nope", false, &flag, packed);
    EXPECT_EQ(result.fail, ConvertFail::kUnknownType);
    EXPECT_TRUE(packed.empty());
}

// The inline custom types behind the vec_msgs message vectors, with the
// introspection the converter plans install by hand: the bridge has no
// installed support for them, so unpack_to_struct and the error half of
// to_cdr are what the vectors prove.
struct VecFlag
{
  bool flag;
};

void vec_flag_init(void * memory, MessageInitialization)
{
  new (memory) VecFlag();
}

void vec_flag_fini(void * memory)
{
  static_cast<VecFlag *>(memory)->~VecFlag();
}

struct VecPair
{
  bool first;
  std::uint16_t second;
};

void vec_pair_init(void * memory, MessageInitialization)
{
  new (memory) VecPair();
}

void vec_pair_fini(void * memory)
{
  static_cast<VecPair *>(memory)->~VecPair();
}

struct VecText
{
  std::string text;
};

void vec_text_init(void * memory, MessageInitialization)
{
  new (memory) VecText();
}

void vec_text_fini(void * memory)
{
  static_cast<VecText *>(memory)->~VecText();
}

struct VecSmall
{
  std::vector<std::uint8_t> items;
};

void vec_small_init(void * memory, MessageInitialization)
{
  new (memory) VecSmall();
}

void vec_small_fini(void * memory)
{
  static_cast<VecSmall *>(memory)->~VecSmall();
}

// The address of one scalar field: every scalar member but a string needs a
// getter, or the decode falls into the boolean assign path with no assign.
template<typename S, typename F, F S::*M>
void * vec_field_get(void * memory, std::size_t index)
{
  (void)index;
  return &((static_cast<S *>(memory)->*M));
}

void * vec_small_get(void * memory, std::size_t index)
{
  return &(static_cast<VecSmall *>(memory)->items[index]);
}

void vec_small_resize(void * memory, std::size_t size)
{
  static_cast<VecSmall *>(memory)->items.resize(size);
}

struct VecIntegers
{
  std::int64_t i64;
  std::uint64_t u64;
  std::int32_t i32;
  std::uint32_t u32;
  std::int16_t i16;
  std::uint16_t u16;
  std::int8_t i8;
  std::uint8_t u8;
};

void vec_integers_init(void * memory, MessageInitialization)
{
  new (memory) VecIntegers();
}

void vec_integers_fini(void * memory)
{
  static_cast<VecIntegers *>(memory)->~VecIntegers();
}

static_assert(sizeof(VecPair) == 4u, "the bool pads to the uint16");
static_assert(offsetof(VecPair, second) == 2u, "the uint16 follows the padding");
static_assert(
  sizeof(VecIntegers) == 32u, "the fields pack with no padding; alignment pads the tail");
static_assert(sizeof(VecFlag) == 1u, "the lone bool sits at offset 0");
static_assert(sizeof(VecText) == sizeof(std::string), "the lone string sits at offset 0");
static_assert(
  sizeof(VecSmall) == sizeof(std::vector<std::uint8_t>), "the lone sequence sits at offset 0");

using rosidl_typesupport_introspection_cpp::ROS_TYPE_INT8;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_INT16;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_INT64;
using rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT32;

bool install_vec_plans(Converter & converter)
{
  static MessageMember flag_field{};
  flag_field.name_ = "flag";
  flag_field.type_id_ = ROS_TYPE_BOOLEAN;
  flag_field.get_function = vec_field_get<VecFlag, bool, &VecFlag::flag>;
  static MessageMembers flag_members{};
  flag_members.message_namespace_ = "vec_msgs";
  flag_members.message_name_ = "Flag";
  flag_members.member_count_ = 1;
  flag_members.size_of_ = sizeof(VecFlag);
  flag_members.members_ = &flag_field;
  flag_members.init_function = vec_flag_init;
  flag_members.fini_function = vec_flag_fini;
  static const rosidl_message_type_support_t flag_handle = [] {
    rosidl_message_type_support_t handle{};
    handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
    handle.data = &flag_members;
    return handle;
  }();
  if (!converter.install_plan_for_test("vec_msgs/msg/Flag", &flag_handle)) {
    return false;
  }

  static MessageMember pair_fields[2]{};
  pair_fields[0].name_ = "first";
  pair_fields[0].type_id_ = ROS_TYPE_BOOLEAN;
  pair_fields[0].offset_ = offsetof(VecPair, first);
  pair_fields[0].get_function = vec_field_get<VecPair, bool, &VecPair::first>;
  pair_fields[1].name_ = "second";
  pair_fields[1].type_id_ = ROS_TYPE_UINT16;
  pair_fields[1].offset_ = offsetof(VecPair, second);
  pair_fields[1].get_function = vec_field_get<VecPair, std::uint16_t, &VecPair::second>;
  static MessageMembers pair_members{};
  pair_members.message_namespace_ = "vec_msgs";
  pair_members.message_name_ = "Pair";
  pair_members.member_count_ = 2;
  pair_members.size_of_ = sizeof(VecPair);
  pair_members.members_ = pair_fields;
  pair_members.init_function = vec_pair_init;
  pair_members.fini_function = vec_pair_fini;
  static const rosidl_message_type_support_t pair_handle = [] {
    rosidl_message_type_support_t handle{};
    handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
    handle.data = &pair_members;
    return handle;
  }();
  if (!converter.install_plan_for_test("vec_msgs/msg/Pair", &pair_handle)) {
    return false;
  }

  static MessageMember text_field{};
  text_field.name_ = "text";
  text_field.type_id_ = ROS_TYPE_STRING;
  static MessageMembers text_members{};
  text_members.message_namespace_ = "vec_msgs";
  text_members.message_name_ = "Text";
  text_members.member_count_ = 1;
  text_members.size_of_ = sizeof(VecText);
  text_members.members_ = &text_field;
  text_members.init_function = vec_text_init;
  text_members.fini_function = vec_text_fini;
  static const rosidl_message_type_support_t text_handle = [] {
    rosidl_message_type_support_t handle{};
    handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
    handle.data = &text_members;
    return handle;
  }();
  if (!converter.install_plan_for_test("vec_msgs/msg/Text", &text_handle)) {
    return false;
  }

  static MessageMember small_field{};
  small_field.name_ = "items";
  small_field.type_id_ = ROS_TYPE_UINT8;
  small_field.is_array_ = true;
  small_field.is_upper_bound_ = true;
  small_field.array_size_ = 4;
  small_field.get_function = vec_small_get;
  small_field.resize_function = vec_small_resize;
  static MessageMembers small_members{};
  small_members.message_namespace_ = "vec_msgs";
  small_members.message_name_ = "Small";
  small_members.member_count_ = 1;
  small_members.size_of_ = sizeof(VecSmall);
  small_members.members_ = &small_field;
  small_members.init_function = vec_small_init;
  small_members.fini_function = vec_small_fini;
  static const rosidl_message_type_support_t small_handle = [] {
    rosidl_message_type_support_t handle{};
    handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
    handle.data = &small_members;
    return handle;
  }();
  if (!converter.install_plan_for_test("vec_msgs/msg/Small", &small_handle)) {
    return false;
  }

  static MessageMember bytes_field{};
  bytes_field.name_ = "items";
  bytes_field.type_id_ = ROS_TYPE_UINT8;
  bytes_field.is_array_ = true;
  bytes_field.is_upper_bound_ = true;
  bytes_field.array_size_ = 300;
  bytes_field.get_function = vec_small_get;
  bytes_field.resize_function = vec_small_resize;
  static MessageMembers bytes_members{};
  bytes_members.message_namespace_ = "vec_msgs";
  bytes_members.message_name_ = "Bytes";
  bytes_members.member_count_ = 1;
  bytes_members.size_of_ = sizeof(VecSmall);
  bytes_members.members_ = &bytes_field;
  bytes_members.init_function = vec_small_init;
  bytes_members.fini_function = vec_small_fini;
  static const rosidl_message_type_support_t bytes_handle = [] {
    rosidl_message_type_support_t handle{};
    handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
    handle.data = &bytes_members;
    return handle;
  }();
  if (!converter.install_plan_for_test("vec_msgs/msg/Bytes", &bytes_handle)) {
    return false;
  }

  static MessageMember integers_fields[8]{};
  integers_fields[0].name_ = "i64";
  integers_fields[0].type_id_ = ROS_TYPE_INT64;
  integers_fields[0].offset_ = offsetof(VecIntegers, i64);
  integers_fields[0].get_function = vec_field_get<VecIntegers, std::int64_t, &VecIntegers::i64>;
  integers_fields[1].name_ = "u64";
  integers_fields[1].type_id_ = ROS_TYPE_UINT64;
  integers_fields[1].offset_ = offsetof(VecIntegers, u64);
  integers_fields[1].get_function = vec_field_get<VecIntegers, std::uint64_t, &VecIntegers::u64>;
  integers_fields[2].name_ = "i32";
  integers_fields[2].type_id_ = ROS_TYPE_INT32;
  integers_fields[2].offset_ = offsetof(VecIntegers, i32);
  integers_fields[2].get_function = vec_field_get<VecIntegers, std::int32_t, &VecIntegers::i32>;
  integers_fields[3].name_ = "u32";
  integers_fields[3].type_id_ = ROS_TYPE_UINT32;
  integers_fields[3].offset_ = offsetof(VecIntegers, u32);
  integers_fields[3].get_function = vec_field_get<VecIntegers, std::uint32_t, &VecIntegers::u32>;
  integers_fields[4].name_ = "i16";
  integers_fields[4].type_id_ = ROS_TYPE_INT16;
  integers_fields[4].offset_ = offsetof(VecIntegers, i16);
  integers_fields[4].get_function = vec_field_get<VecIntegers, std::int16_t, &VecIntegers::i16>;
  integers_fields[5].name_ = "u16";
  integers_fields[5].type_id_ = ROS_TYPE_UINT16;
  integers_fields[5].offset_ = offsetof(VecIntegers, u16);
  integers_fields[5].get_function = vec_field_get<VecIntegers, std::uint16_t, &VecIntegers::u16>;
  integers_fields[6].name_ = "i8";
  integers_fields[6].type_id_ = ROS_TYPE_INT8;
  integers_fields[6].offset_ = offsetof(VecIntegers, i8);
  integers_fields[6].get_function = vec_field_get<VecIntegers, std::int8_t, &VecIntegers::i8>;
  integers_fields[7].name_ = "u8";
  integers_fields[7].type_id_ = ROS_TYPE_UINT8;
  integers_fields[7].offset_ = offsetof(VecIntegers, u8);
  integers_fields[7].get_function = vec_field_get<VecIntegers, std::uint8_t, &VecIntegers::u8>;
  static MessageMembers integers_members{};
  integers_members.message_namespace_ = "vec_msgs";
  integers_members.message_name_ = "Integers";
  integers_members.member_count_ = 8;
  integers_members.size_of_ = sizeof(VecIntegers);
  integers_members.members_ = integers_fields;
  integers_members.init_function = vec_integers_init;
  integers_members.fini_function = vec_integers_fini;
  static const rosidl_message_type_support_t integers_handle = [] {
    rosidl_message_type_support_t handle{};
    handle.typesupport_identifier = "rosidl_typesupport_introspection_cpp";
    handle.data = &integers_members;
    return handle;
  }();
  return converter.install_plan_for_test("vec_msgs/msg/Integers", &integers_handle);
}

// covers: ENC-2, ENC-6, ENC-9, ENC-14, ENC-16, ENC-17, ENC-18
// covers: VAR-1
TEST(ConverterVectorsCustom, RejectsAndUnpacksInlineTypes)
{
  Converter converter;
  ASSERT_TRUE(install_vec_plans(converter));
  std::vector<std::filesystem::path> files;
  for (const auto & entry : std::filesystem::directory_iterator(R2S_MESSAGES_VECTOR_DIR)) {
  if (entry.path().extension() == ".yaml") {
    files.push_back(entry.path());
  }
  }
  std::sort(files.begin(), files.end());
  ASSERT_FALSE(files.empty()) << "no message vectors found";

  for (const auto & file : files) {
  const YAML::Node node = YAML::LoadFile(file);
  if (!node["rejects"].IsDefined() && !node["definitions"].IsDefined()) {
    continue;
  }
  const std::string name = node["name"].as<std::string>();
  const std::string type = node["type"].as<std::string>();
  const bool narrow = node["profile"]["narrow_float64"].as<bool>();
  const std::vector<std::uint8_t> payload = bytes_of(node["payload"].as<std::string>());
  SCOPED_TRACE(name);
  if (node["definitions"].IsDefined()) {
    ASSERT_TRUE(node["definitions"][type].IsDefined())
      << name << " carries its inline definition";
  }
  if (node["rejects"].IsDefined()) {
    std::vector<std::uint8_t> cdr;
    const ConvertResult result =
    converter.to_cdr(type, narrow, payload.data(), payload.size(), cdr);
    if (name == "bool_reject") {
      EXPECT_EQ(result.fail, ConvertFail::kBadBool);
      EXPECT_EQ(result.field, 0u);
    } else if (name == "string_nul_reject") {
      EXPECT_EQ(result.fail, ConvertFail::kNulInString);
      EXPECT_EQ(result.field, 0u);
    } else if (name == "bounded_over_reject") {
      EXPECT_EQ(result.fail, ConvertFail::kOverBound);
      EXPECT_EQ(result.field, 0u);
    } else if (name == "truncated_reject") {
      EXPECT_EQ(result.fail, ConvertFail::kTruncated);
      EXPECT_EQ(result.field, 1u);
    } else if (name == "trailing_reject") {
      EXPECT_EQ(result.fail, ConvertFail::kTrailing);
      EXPECT_EQ(result.field, 0xFFu);
    } else {
      FAIL() << "no rejection for vector " << name;
    }
  } else if (type == "vec_msgs/msg/Integers") {
    VecIntegers msg{};
    const ConvertResult result =
    converter.unpack_to_struct(type, narrow, payload.data(), payload.size(), &msg);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << name;
    if (name == "integers_min") {
      EXPECT_EQ(msg.i64, INT64_MIN);
      EXPECT_EQ(msg.u64, 0u);
      EXPECT_EQ(msg.i32, INT32_MIN);
      EXPECT_EQ(msg.u32, 0u);
      EXPECT_EQ(msg.i16, INT16_MIN);
      EXPECT_EQ(msg.u16, 0u);
      EXPECT_EQ(msg.i8, INT8_MIN);
      EXPECT_EQ(msg.u8, 0u);
    } else if (name == "integers_max") {
      EXPECT_EQ(msg.i64, INT64_MAX);
      EXPECT_EQ(msg.u64, UINT64_MAX);
      EXPECT_EQ(msg.i32, INT32_MAX);
      EXPECT_EQ(msg.u32, UINT32_MAX);
      EXPECT_EQ(msg.i16, INT16_MAX);
      EXPECT_EQ(msg.u16, UINT16_MAX);
      EXPECT_EQ(msg.i8, INT8_MAX);
      EXPECT_EQ(msg.u8, UINT8_MAX);
    } else {
      FAIL() << "no values for vector " << name;
    }
  } else if (type == "vec_msgs/msg/Bytes") {
    VecSmall msg;
    const ConvertResult result =
    converter.unpack_to_struct(type, narrow, payload.data(), payload.size(), &msg);
    ASSERT_EQ(result.fail, ConvertFail::kNone) << name;
    ASSERT_EQ(msg.items.size(), 256u) << name;
    for (std::size_t i = 0; i < 256; ++i) {
      EXPECT_EQ(msg.items[i], static_cast<std::uint8_t>(i)) << "element " << i;
    }
  } else {
    FAIL() << "no unpack struct for vector type " << type;
  }
  }
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge
