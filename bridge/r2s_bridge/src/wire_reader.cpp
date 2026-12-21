// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The shared wire cursor: fixed integers assemble little-endian, varints go
// through the core's decoder.
#include "r2s_bridge/wire_reader.hpp"

#include <algorithm>

extern "C" {
#include "r2s/r2s_varint.h"
}

namespace r2s_bridge
{

WireReader::WireReader(const std::uint8_t * data, std::size_t size)
: data_(data), len_(size)
{
}

bool WireReader::u8(std::uint8_t & out)
{
  if (remaining() < 1u) {
    return false;
  }
  out = data_[pos_++];
  return true;
}

bool WireReader::u16(std::uint16_t & out)
{
  if (remaining() < 2u) {
    return false;
  }
  out = static_cast<std::uint16_t>(data_[pos_] | (data_[pos_ + 1u] << 8u));
  pos_ += 2u;
  return true;
}

bool WireReader::u32(std::uint32_t & out)
{
  if (remaining() < 4u) {
    return false;
  }
  out = static_cast<std::uint32_t>(data_[pos_]) | (static_cast<std::uint32_t>(data_[pos_ + 1u]) <<
    8u) |
    (static_cast<std::uint32_t>(data_[pos_ + 2u]) << 16u) |
    (static_cast<std::uint32_t>(data_[pos_ + 3u]) << 24u);
  pos_ += 4u;
  return true;
}

bool WireReader::u64(std::uint64_t & out)
{
  if (remaining() < 8u) {
    return false;
  }
  out = 0;
  for (std::size_t i = 0; i < 8u; ++i) {
    out |= static_cast<std::uint64_t>(data_[pos_ + i]) << (8u * i);
  }
  pos_ += 8u;
  return true;
}

WireVarint WireReader::varint(std::uint32_t & value)
{
  if (remaining() == 0u) {
    return WireVarint::kTruncated;
  }
  // The decoder reads at most 3 bytes, so clamping a longer tail to its
  // length type hides no truncation: fewer than 3 bytes left still fails.
  const std::uint16_t len =
    remaining() > R2S_VARINT_MAX ? static_cast<std::uint16_t>(R2S_VARINT_MAX) :
    static_cast<std::uint16_t>(remaining());
  std::uint16_t decoded = 0;
  std::uint8_t used = 0;
  const int8_t rc = r2s_varint_decode(data_ + pos_, len, &decoded, &used);
  if (rc == R2S_VARINT_OK) {
    value = decoded;
    pos_ += used;
    return WireVarint::kOk;
  }
  if (rc == R2S_VARINT_ERR_TRUNCATED) {
    return WireVarint::kTruncated;
  }
  return WireVarint::kMalformed;
}

bool WireReader::string(std::string & out)
{
  std::uint32_t length = 0;
  if (varint(length) != WireVarint::kOk) {
    return false;
  }
  if (length == 0u) {
    out.clear();
    return true;
  }
  if (length > remaining()) {
    return false;
  }
  out.assign(reinterpret_cast<const char *>(data_ + pos_), length);
  pos_ += length;
  return true;
}

bool WireReader::rest(std::vector<std::uint8_t> & out)
{
  if (pos_ == len_) {
    out.clear();
    return true;
  }
  out.assign(data_ + pos_, data_ + len_);
  pos_ = len_;
  return true;
}

bool WireReader::at_end() const
{
  return pos_ == len_;
}

std::size_t WireReader::remaining() const
{
  return len_ - pos_;
}

const std::uint8_t * WireReader::position() const
{
  return data_ + pos_;
}

void WireReader::advance(std::size_t count)
{
  pos_ = std::min(pos_ + count, len_);
}

}  // namespace r2s_bridge
