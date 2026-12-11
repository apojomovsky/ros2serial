// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Device-supplied text, made safe for logs and diagnostics: control bytes
// and invalid UTF-8 are escaped, and the result is capped. One funnel for
// every string the MCU announces or sends (spec/protocol.md, [LOG-5]).
#ifndef R2S_BRIDGE__SANITIZE_HPP_
#define R2S_BRIDGE__SANITIZE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>

namespace r2s_bridge
{

/// The longest sanitised string, in bytes before the truncation marker.
inline constexpr std::size_t kSanitizeMaxLen = 256;

/// Makes device text safe for a log line or a diagnostics value.
/**
 * Printable ASCII passes through, including the backslash the escapes use,
 * so escaping twice changes nothing. Each control byte (C0, C1 and DEL)
 * becomes a lowercase \xNN escape, valid UTF-8 multibyte sequences pass
 * through, and any other byte becomes U+FFFD. Past max_len bytes the text
 * is cut on a character boundary with a " ...[truncated N]" marker naming
 * the dropped byte count.
 *
 * \param[in] text the device bytes to render.
 * \param[in] max_len the cap in bytes, before the marker.
 * \return The printable rendering.
 */
std::string sanitize_device_text(const std::string & text, std::size_t max_len = kSanitizeMaxLen);

/// Throttles one repeated warning stream while its counter stays exact.
/**
 * The first allow for a key passes, repeats within the interval are
 * suppressed and counted, and the first allow past the interval passes
 * again. The caller appends the suppressed count to the re-emitted line,
 * so no drop goes unreported ([SES-46]). Single-threaded; the caller
 * serializes allow and suppressed.
 */
class DropThrottle
{
public:
  /// Starts empty, with every key allowed once.
  /**
   * \param[in] interval how long a repeat stays suppressed.
   */
  explicit DropThrottle(std::chrono::milliseconds interval = std::chrono::seconds(5));

  /// Whether the caller may emit for key now.
  /**
   * A pass resets the suppressed count for key; a suppression increments
   * it. Times are steady-clock milliseconds, like the session's now_ms.
   *
   * \param[in] key the warning stream, usually one call site and topic.
   * \param[in] now_ms the current steady time in milliseconds.
   * \return True when the line may be emitted now.
   */
  bool allow(const std::string & key, std::int64_t now_ms);

  /// How many emissions for key were suppressed since the last pass.
  /**
   * \param[in] key the warning stream to ask about.
   * \return The suppressed count, or 0 past the last pass.
   */
  std::size_t suppressed(const std::string & key) const;

private:
  std::chrono::milliseconds interval_;
  std::map<std::string, std::int64_t> last_;
  std::map<std::string, std::size_t> suppressed_;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__SANITIZE_HPP_
