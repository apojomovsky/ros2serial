// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#include <gtest/gtest.h>

#include <chrono>
#include <string>

#include "r2s_bridge/sanitize.hpp"

namespace r2s_bridge
{
namespace
{

// covers: LOG-5
TEST(Sanitize, EscapesControlBytes)
{
  EXPECT_EQ(sanitize_device_text("hot\x1b" "[2Jcold"), "hot\\x1b[2Jcold");
  EXPECT_EQ(sanitize_device_text("bell\x07"), "bell\\x07");
  EXPECT_EQ(sanitize_device_text(std::string("nul\x00" "byte", 8u), 64), "nul\\x00byte");
  EXPECT_EQ(sanitize_device_text("plain text 123"), "plain text 123");
}

// covers: LOG-5
TEST(Sanitize, PassesValidUtf8Through)
{
  const std::string text = "temp \xc2\xb0" "C";
  EXPECT_EQ(sanitize_device_text(text), text);
}

// covers: LOG-5
TEST(Sanitize, ReplacesInvalidUtf8)
{
  EXPECT_EQ(sanitize_device_text("bad\xff" "byte"), "bad\xef\xbf\xbd" "byte");
  // A lone C1 byte is a control byte first, so it escapes instead of
  // becoming the replacement character.
  EXPECT_EQ(sanitize_device_text("\x80" "alone"), "\\x80alone");
}

// covers: LOG-5
TEST(Sanitize, CapsTheLength)
{
  const std::string text(300u, 'a');
  const std::string out = sanitize_device_text(text, 256u);
  EXPECT_LT(out.size(), text.size());
  EXPECT_NE(out.find("truncated"), std::string::npos);
  EXPECT_EQ(sanitize_device_text("short", 256u), "short");
}

// covers: LOG-5
TEST(Sanitize, EscapingIsIdempotent)
{
  const std::string once = sanitize_device_text("a\x1b" "b\xff");
  EXPECT_EQ(sanitize_device_text(once), once);
}

// covers: SES-46
TEST(DropThrottle, PassesTheFirstWarningThenHolds)
{
  DropThrottle throttle(std::chrono::seconds(5));
  EXPECT_TRUE(throttle.allow("key", 0));
  EXPECT_EQ(throttle.suppressed("key"), 0u);
  EXPECT_FALSE(throttle.allow("key", 1));
  EXPECT_FALSE(throttle.allow("key", 2));
  EXPECT_EQ(throttle.suppressed("key"), 2u);
  EXPECT_FALSE(throttle.allow("key", 4999));
  EXPECT_TRUE(throttle.allow("key", 5000));
  EXPECT_EQ(throttle.suppressed("key"), 0u);
}

// covers: SES-46
TEST(DropThrottle, KeysAreIndependent)
{
  DropThrottle throttle(std::chrono::seconds(5));
  EXPECT_TRUE(throttle.allow("a", 0));
  EXPECT_TRUE(throttle.allow("b", 0));
  EXPECT_FALSE(throttle.allow("a", 1));
  EXPECT_FALSE(throttle.allow("b", 1));
  EXPECT_TRUE(throttle.allow("a", 5000));
  EXPECT_FALSE(throttle.allow("b", 4999));
}

}  // namespace
}  // namespace r2s_bridge
