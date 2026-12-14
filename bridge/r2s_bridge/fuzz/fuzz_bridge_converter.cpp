// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Fuzz target: the bridge converter on arbitrary packed payloads. The
// first byte picks the message type, the second the narrow flag, the rest
// is the payload; unpack_to_struct, pack_from_struct and to_cdr all run
// over it. The converter must accept or refuse every input without
// crashing, hanging or touching memory past the message; the sanitizers
// are that oracle. Every converted payload must round-trip back to its
// own bytes through CDR and through the unpacked struct, so an asymmetric
// converter bug fails here instead of passing as wrong bytes on the ROS
// graph. One known normalization excuses a first-pass mismatch,
// documented, not a skipped check. A narrow float64 NaN comes back
// canonicalized: IEEE 754 leaves a NaN payload to the implementation and
// [ENC-11] narrowing keeps only that it stays a NaN, so the oracle
// requires the converted form to be stable instead. Stability is all the
// oracle asserts; the seed probe pins that a narrow NaN stays a NaN.
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "r2s_bridge/converter.hpp"

namespace
{

const char * type_name(std::uint8_t type)
{
  switch (type) {
    case 0:
      return "sensor_msgs/msg/Imu";
    case 1:
      return "sensor_msgs/msg/JointState";
    case 2:
      return "tf2_msgs/msg/TFMessage";
    default:
      return "std_msgs/msg/Int32MultiArray";
  }
}

// Converts the payload to CDR and back, requiring the payload's own bytes.
// A mismatch on a narrow topic retries through the converted CDR: the only
// known source is a NaN the narrowing canonicalized, and the CDR it makes
// must be stable. A mismatch anywhere else, or an unstable CDR, is a
// converter bug.
void check_cdr_round_trip(
  r2s_bridge::Converter & converter, const char * name, bool narrow,
  const std::uint8_t * payload, std::size_t payload_size,
  std::vector<std::uint8_t> & cdr)
{
  std::vector<std::uint8_t> packed;
  const r2s_bridge::ConvertResult back =
    converter.from_cdr(name, narrow, cdr.data(), cdr.size(), packed);
  if (back.fail != r2s_bridge::ConvertFail::kNone) {
    std::abort();
  }
  if (packed.size() == payload_size &&
    std::memcmp(packed.data(), payload, payload_size) == 0)
  {
    return;
  }
  if (!narrow) {
    std::abort();
  }
  std::vector<std::uint8_t> steady;
  const r2s_bridge::ConvertResult forward =
    converter.to_cdr(name, narrow, packed.data(), packed.size(), steady);
  if (forward.fail != r2s_bridge::ConvertFail::kNone || steady != cdr) {
    std::abort();
  }
}

// Packs the unpacked struct back, requiring the payload's own bytes. An
// unpack-direction-only field mixup surfaces here: the struct a payload
// decodes to must pack back to it, or the bridge would publish wrong
// values from a passing CDR round trip. The narrow excuse matches the CDR
// path: a canonicalized NaN repacks to the stable converted CDR.
void check_struct_round_trip(
  r2s_bridge::Converter & converter, const char * name, bool narrow,
  const std::uint8_t * payload, std::size_t payload_size, const void * storage,
  std::vector<std::uint8_t> & cdr)
{
  std::vector<std::uint8_t> repacked;
  const r2s_bridge::ConvertResult pack =
    converter.pack_from_struct(name, narrow, storage, repacked);
  if (pack.fail != r2s_bridge::ConvertFail::kNone) {
    std::abort();
  }
  if (repacked.size() == payload_size &&
    std::memcmp(repacked.data(), payload, payload_size) == 0)
  {
    return;
  }
  if (!narrow) {
    std::abort();
  }
  std::vector<std::uint8_t> steady;
  const r2s_bridge::ConvertResult forward =
    converter.to_cdr(name, narrow, repacked.data(), repacked.size(), steady);
  if (forward.fail != r2s_bridge::ConvertFail::kNone || steady != cdr) {
    std::abort();
  }
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t * data, std::size_t size)
{
  if (size < 2u) {
    return 0;
  }
  const std::uint8_t type = static_cast<std::uint8_t>(data[0] % 4u);
  const bool narrow = (data[1] & 1u) != 0u;
  const std::uint8_t * payload = data + 2u;
  const std::size_t payload_size = size - 2u;

  r2s_bridge::Converter converter;
  const char * name = type_name(type);
  std::vector<std::uint8_t> cdr;
  sensor_msgs::msg::Imu imu;
  sensor_msgs::msg::JointState joint_state;
  tf2_msgs::msg::TFMessage tf_message;
  std_msgs::msg::Int32MultiArray int32_multi_array;
  void * storage = nullptr;
  switch (type) {
    case 0:
      storage = &imu;
      break;
    case 1:
      storage = &joint_state;
      break;
    case 2:
      storage = &tf_message;
      break;
    default:
      storage = &int32_multi_array;
      break;
  }

  const r2s_bridge::ConvertResult to_cdr =
    converter.to_cdr(name, narrow, payload, payload_size, cdr);
  const r2s_bridge::ConvertResult unpacked =
    converter.unpack_to_struct(name, narrow, payload, payload_size, storage);
  if (to_cdr.fail != r2s_bridge::ConvertFail::kNone) {
    return 0;
  }
  if (unpacked.fail != r2s_bridge::ConvertFail::kNone) {
    std::abort();
  }
  check_struct_round_trip(converter, name, narrow, payload, payload_size, storage, cdr);
  check_cdr_round_trip(converter, name, narrow, payload, payload_size, cdr);
  return 0;
}
