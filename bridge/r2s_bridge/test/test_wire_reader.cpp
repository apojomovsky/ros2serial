// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The shared wire reader against the spec varint vectors: every basic vector
// decodes to its value, and every invalid vector fails with its rule's
// outcome ([VAR-2] and [VAR-4] are malformed, [VAR-3] is truncated).
// covers: VAR-1, VAR-2, VAR-3, VAR-4
#include <gtest/gtest.h>

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "r2s_bridge/wire_reader.hpp"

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

TEST(WireReader, DecodesEveryBasicVector)
{
  const YAML::Node vectors =
    YAML::LoadFile(std::string(R2S_VARINT_VECTOR_DIR) + "/basic.yaml");
  ASSERT_TRUE(vectors["cases"].IsSequence());
  for (const YAML::Node & entry : vectors["cases"]) {
    const std::string encoded = entry["encoded"].as<std::string>();
    const std::vector<std::uint8_t> bytes = bytes_of(encoded);
    WireReader reader(bytes.data(), bytes.size());
    std::uint32_t value = 0;
    EXPECT_EQ(reader.varint(value), WireVarint::kOk) << "encoded " << encoded;
    EXPECT_EQ(value, entry["value"].as<std::uint32_t>()) << "encoded " << encoded;
    EXPECT_TRUE(reader.at_end()) << "encoded " << encoded;
  }
}

TEST(WireReader, DecodesThroughTheCoreOnALongTail)
{
  // The decoder reads at most 3 bytes, so a tail longer than its length
  // type still decodes through the core.
  const std::vector<std::uint8_t> bytes(70000u, 0x00u);
  WireReader reader(bytes.data(), bytes.size());
  std::uint32_t value = 0;
  EXPECT_EQ(reader.varint(value), WireVarint::kOk);
  EXPECT_EQ(value, 0u);
  EXPECT_EQ(reader.remaining(), bytes.size() - 1u);
}

TEST(WireReader, RejectsEveryInvalidVector)
{
  const YAML::Node vectors =
    YAML::LoadFile(std::string(R2S_VARINT_VECTOR_DIR) + "/invalid.yaml");
  ASSERT_TRUE(vectors["cases"].IsSequence());
  for (const YAML::Node & entry : vectors["cases"]) {
    const std::string encoded = entry["encoded"].as<std::string>();
    const std::vector<std::uint8_t> bytes = bytes_of(encoded);
    WireReader reader(bytes.data(), bytes.size());
    std::uint32_t value = 0;
    const WireVarint result = reader.varint(value);
    const std::string rule = entry["reject"].as<std::string>();
    if (rule == "VAR-3") {
      EXPECT_EQ(result, WireVarint::kTruncated) << "encoded " << encoded;
    } else {
      EXPECT_EQ(result, WireVarint::kMalformed) << "encoded " << encoded;
    }
  }
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge
