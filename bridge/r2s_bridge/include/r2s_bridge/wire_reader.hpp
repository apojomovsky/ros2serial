// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One cursor over packed wire bytes for the session and the converter, which
// used to parse varints on their own with subtly different rejection paths.
// Varints decode through the core, so the bridge shares the MCU's verdicts.
#ifndef R2S_BRIDGE__WIRE_READER_HPP_
#define R2S_BRIDGE__WIRE_READER_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace r2s_bridge
{

/// Why a varint read failed.
/**
 * Truncated is [VAR-3]: the payload ended first. Malformed is [VAR-2] or
 * [VAR-4]: the value overflows 16 bits, the third byte stays continued, or
 * the encoding is not the shortest one.
 */
enum class WireVarint : std::uint8_t
{
  kOk,  ///< The varint decoded.
  kTruncated,  ///< The payload ended first [VAR-3].
  kMalformed,  ///< The encoding breaks [VAR-2] or [VAR-4].
};

/// Reads packed wire fields out of a payload, failing when it ends first.
/**
 * A short payload is a malformed frame, never a partial read. Varints
 * decode through the core's decoder, so the rejection paths match the
 * MCU's codec on every caller.
 */
class WireReader
{
public:
  /// Starts a reader over data.
  /**
   * The caller keeps data alive past the last read.
   *
   * \param[in] data the payload bytes to read.
   * \param[in] size how many bytes data holds.
   */
  WireReader(const std::uint8_t * data, std::size_t size);

  /// Reads one byte.
  /**
   * \param[out] out the byte.
   * \return True when a byte was left.
   */
  bool u8(std::uint8_t & out);

  /// Reads one little-endian 16-bit value.
  /**
   * \param[out] out the value.
   * \return True when two bytes were left.
   */
  bool u16(std::uint16_t & out);

  /// Reads one little-endian 32-bit value.
  /**
   * \param[out] out the value.
   * \return True when four bytes were left.
   */
  bool u32(std::uint32_t & out);

  /// Reads one little-endian 64-bit value.
  /**
   * \param[out] out the value.
   * \return True when eight bytes were left.
   */
  bool u64(std::uint64_t & out);

  /// Reads one [VAR-1] length through the core's decoder.
  /**
   * Malformed covers [VAR-2] and [VAR-4]; truncated is [VAR-3], which wins
   * when the payload ends first. A failure moves no bytes.
   *
   * \param[out] value the decoded length.
   * \return Whether the varint decoded, and why not.
   */
  WireVarint varint(std::uint32_t & value);

  /// Reads a varint length and its bytes, as [ENC-7] lays a string out.
  /**
   * The bytes travel unchecked, so NUL policy stays with the caller.
   *
   * \param[out] out the bytes.
   * \return True when the length decoded and its bytes were left.
   */
  bool string(std::string & out);

  /// Takes the bytes past what the reads above consumed.
  /**
   * \param[out] out the remaining bytes.
   * \return True, so callers chain it with the reads above.
   */
  bool rest(std::vector<std::uint8_t> & out);

  /// Whether every byte was consumed.
  /**
   * \return True when nothing is left.
   */
  bool at_end() const;

  /// How many bytes are left.
  /**
   * \return The unread byte count.
   */
  std::size_t remaining() const;

  /// The next unread byte.
  /**
   * The caller shapes the bytes itself, then skips them with advance().
   * Dereferencing needs one byte left.
   *
   * \return The cursor.
   */
  const std::uint8_t * position() const;

  /// Skips bytes the caller shaped itself through position().
  /**
   * \param[in] count how many bytes to skip.
   * \pre count is at most remaining().
   */
  void advance(std::size_t count);

private:
  const std::uint8_t * data_;
  std::size_t len_;
  std::size_t pos_ = 0;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__WIRE_READER_HPP_
