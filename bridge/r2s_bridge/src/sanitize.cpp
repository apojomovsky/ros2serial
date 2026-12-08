// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Device text escaping and one warning throttle: the rules live in the
// header, this file only renders them.
#include "r2s_bridge/sanitize.hpp"

namespace r2s_bridge
{
namespace
{

// The length of the UTF-8 sequence starting with lead, or 0 when lead
// starts no valid sequence.
std::size_t utf8_length(unsigned char lead)
{
  if (lead < 0x80u) {
    return 1u;
  }
  if (lead >= 0xC2u && lead <= 0xDFu) {
    return 2u;
  }
  if (lead >= 0xE0u && lead <= 0xEFu) {
    return 3u;
  }
  if (lead >= 0xF0u && lead <= 0xF4u) {
    return 4u;
  }
  return 0u;
}

constexpr char kHex[] = "0123456789abcdef";

void append_escaped(std::string & out, unsigned char byte)
{
  out.push_back('\\');
  out.push_back('x');
  out.push_back(kHex[(byte >> 4u) & 0xFu]);
  out.push_back(kHex[byte & 0xFu]);
}

}  // namespace

std::string sanitize_device_text(const std::string & text, std::size_t max_len)
{
  std::string out;
  out.reserve(text.size());
  for (std::size_t i = 0; i < text.size();) {
    const auto byte = static_cast<unsigned char>(text[i]);
    if (byte == 0x7Fu || (byte < 0x20u) || (byte >= 0x80u && byte <= 0x9Fu)) {
      append_escaped(out, byte);
      ++i;
      continue;
    }
    // Every surviving byte runs the length check, including ASCII with a
    // want of 1: one path renders every printable byte, so no lead range
    // stays untested.
    const std::size_t want = utf8_length(byte);
    bool valid = want != 0u && i + want <= text.size();
    for (std::size_t j = 1u; valid && j < want; ++j) {
      const auto cont = static_cast<unsigned char>(text[i + j]);
      if (cont < 0x80u || cont > 0xBFu) {
        valid = false;
      }
    }
    if (valid && (want == 3u)) {
      const auto second = static_cast<unsigned char>(text[i + 1u]);
      if ((byte == 0xE0u && second < 0xA0u) || (byte == 0xEDu && second > 0x9Fu)) {
        valid = false;
      }
    }
    if (valid && (want == 4u)) {
      const auto second = static_cast<unsigned char>(text[i + 1u]);
      if ((byte == 0xF0u && second < 0x90u) || (byte == 0xF4u && second > 0x8Fu)) {
        valid = false;
      }
    }
    if (!valid) {
      out.append("\xef\xbf\xbd");
      ++i;
      continue;
    }
    out.append(text, i, want);
    i += want;
  }
  if (out.size() <= max_len) {
    return out;
  }
  std::string cut = out.substr(0u, max_len);
  // Back up over the split tail of a multibyte character. Out holds only
  // complete sequences, escapes and replacement characters, so walking back
  // over continuations always lands on their lead within a few bytes, and
  // that lead always starts a real sequence.
  std::size_t start = cut.size();
  while (start > 0u &&
    static_cast<unsigned char>(cut[start - 1u]) >= 0x80u &&
    static_cast<unsigned char>(cut[start - 1u]) < 0xC0u)
  {
    --start;
  }
  if (start > 0u && static_cast<unsigned char>(cut[start - 1u]) >= 0x80u) {
    const std::size_t want = utf8_length(static_cast<unsigned char>(cut[start - 1u]));
    if (start - 1u + want > cut.size()) {
      cut.erase(start - 1u);
    }
  }
  cut += " ...[truncated " + std::to_string(out.size() - cut.size()) + "]";
  return cut;
}

DropThrottle::DropThrottle(std::chrono::milliseconds interval)
: interval_(interval)
{
}

bool DropThrottle::allow(const std::string & key, std::int64_t now_ms)
{
  const auto found = last_.find(key);
  if (found == last_.end() || now_ms - found->second >= interval_.count()) {
    last_[key] = now_ms;
    suppressed_[key] = 0u;
    return true;
  }
  ++suppressed_[key];
  return false;
}

std::size_t DropThrottle::suppressed(const std::string & key) const
{
  const auto found = suppressed_.find(key);
  return found == suppressed_.end() ? 0u : found->second;
}

}  // namespace r2s_bridge
