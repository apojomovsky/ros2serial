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

// covers: LOG-5
TEST(Sanitize, EscapesDel)
{
  EXPECT_EQ(sanitize_device_text("a\x7f" "b"), "a\\x7fb");
}

// covers: LOG-5
TEST(Sanitize, PassesThreeAndFourByteSequencesThrough)
{
  EXPECT_EQ(sanitize_device_text("price \xe2\x82\xac" "9"), "price \xe2\x82\xac" "9");
  EXPECT_EQ(sanitize_device_text("smile \xf0\x9f\x98\x80"), "smile \xf0\x9f\x98\x80");
}

// covers: LOG-5
TEST(Sanitize, ReplacesALoneContinuationByte)
{
  EXPECT_EQ(sanitize_device_text("\xa0" "x"), "\xef\xbf\xbd" "x");
}

// covers: LOG-5
TEST(Sanitize, ReplacesATruncatedSequenceAtTheEnd)
{
  EXPECT_EQ(sanitize_device_text("abc\xe2\x82"), "abc\xef\xbf\xbd" "\\x82");
}

// covers: LOG-5
TEST(Sanitize, ReplacesAnInvalidContinuationByte)
{
  EXPECT_EQ(sanitize_device_text("\xc2" "A"), "\xef\xbf\xbd" "A");
  EXPECT_EQ(sanitize_device_text("\xc2" "\xc0"), "\xef\xbf\xbd" "\xef\xbf\xbd");
}

// covers: LOG-5
TEST(Sanitize, PassesValidBoundaryLeadsThrough)
{
  EXPECT_EQ(sanitize_device_text("\xe0\xa0\x80"), "\xe0\xa0\x80");
  EXPECT_EQ(sanitize_device_text("\xed\x9f\xbf"), "\xed\x9f\xbf");
  EXPECT_EQ(sanitize_device_text("\xf4\x8f\xbf\xbe"), "\xf4\x8f\xbf\xbe");
}

// covers: LOG-5
TEST(Sanitize, RejectsOverlongAndSurrogateSequences)
{
  EXPECT_EQ(
    sanitize_device_text("\xe0\x80" "\xaf"), "\xef\xbf\xbd" "\\x80" "\xef\xbf\xbd");
  EXPECT_EQ(
    sanitize_device_text("\xed\xa0" "\x80"), "\xef\xbf\xbd" "\xef\xbf\xbd" "\\x80");
  EXPECT_EQ(
    sanitize_device_text("\xf0\x80" "\x80\xaf"),
    "\xef\xbf\xbd" "\\x80" "\\x80" "\xef\xbf\xbd");
  EXPECT_EQ(
    sanitize_device_text("\xf4\x90" "\x80\x80"),
    "\xef\xbf\xbd" "\\x90" "\\x80" "\\x80");
}

// covers: LOG-5
TEST(Sanitize, TruncationBacksOverASplitSequence)
{
  EXPECT_EQ(sanitize_device_text("abcd\xe2\x82\xac", 5u), "abcd ...[truncated 3]");
  EXPECT_EQ(
    sanitize_device_text("\xc3\xa9" + std::string(300u, 'z'), 2u),
    "\xc3\xa9 ...[truncated 300]");
  EXPECT_EQ(sanitize_device_text("abc", 0u), " ...[truncated 3]");
}

// covers: LOG-5
TEST(Sanitize, PassesAValidDfLeadThrough)
{
  EXPECT_EQ(sanitize_device_text("x\xdf\xbf"), "x\xdf\xbf");
}

// covers: LOG-5
TEST(Sanitize, PassesAValidE0LeadAfterAscii)
{
  EXPECT_EQ(sanitize_device_text("x\xe0\xa0\x80"), "x\xe0\xa0\x80");
}

// covers: LOG-5
TEST(Sanitize, PassesAValidF0LeadThrough)
{
  EXPECT_EQ(sanitize_device_text("x\xf0\x90\x8d\x88"), "x\xf0\x90\x8d\x88");
}

// covers: LOG-5
TEST(Sanitize, EscapesA9fControlByte)
{
  EXPECT_EQ(sanitize_device_text("a\x9f" "b"), "a\\x9fb");
}

// covers: LOG-5
TEST(Sanitize, KeepsATextExactlyAtTheLimit)
{
  EXPECT_EQ(sanitize_device_text("abc", 3u), "abc");
}

// covers: LOG-5
TEST(Sanitize, TruncationDropsASplitLeadAtTheLimit)
{
  EXPECT_EQ(sanitize_device_text("\xe2\x82\xac", 2u), " ...[truncated 3]");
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
