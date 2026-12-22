// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#if defined(__linux__)
#include <linux/serial.h>
#include <sys/ioctl.h>
#endif

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "manual_clock.hpp"
#include "r2s_bridge/framing.hpp"
#include "r2s_bridge/termios_transport.hpp"

extern "C" {
#include "r2s/r2s_crc.h"
#include "r2s/r2s_rcobs.h"
}

namespace r2s_bridge
{
namespace
{

// A pseudo terminal stands in for a serial adapter: the kernel applies the same
// tty settings to it, so these tests never need a device.
class Pty
{
public:
  Pty()
  {
    if (openpty(&master_, &slave_, nullptr, nullptr, nullptr) != 0) {
      throw std::runtime_error(std::string("openpty failed: ") + std::strerror(errno));
    }
    char name[256]{};
    if (ptsname_r(master_, name, sizeof name) != 0) {
      throw std::runtime_error(std::string("ptsname_r failed: ") + std::strerror(errno));
    }
    name_ = name;
  }

  ~Pty()
  {
    close_master();
    if (slave_ >= 0) {
      ::close(slave_);
    }
  }

  Pty(const Pty &) = delete;
  Pty & operator=(const Pty &) = delete;

  const std::string & name() const
  {
    return name_;
  }
  int master() const
  {
    return master_;
  }
  int slave() const
  {
    return slave_;
  }

  void close_master()
  {
    if (master_ >= 0) {
      ::close(master_);
      master_ = -1;
    }
  }

private:
  int master_ = -1;
  int slave_ = -1;
  std::string name_;
};

TermiosOptions OptionsFor(const Pty & pty)
{
  TermiosOptions options;
  options.port = pty.name();
  return options;
}

// The busy message the constructor throws, quoted verbatim in
// docs/troubleshooting.md: the tests pin it exactly, not by substring.
std::string BusyMessage(const std::string & port)
{
  return port +
         " is busy: another program holds it (another r2s_bridge, a serial monitor, "
         "ModemManager); close it and the bridge reconnects";
}

termios AttributesOf(int fd)
{
  termios attributes{};
  if (tcgetattr(fd, &attributes) != 0) {
    throw std::runtime_error(std::string("tcgetattr failed: ") + std::strerror(errno));
  }
  return attributes;
}

// A TermiosSyscalls that fails scripted calls with a scripted errno and
// runs the real syscall for everything else, so the transport still opens a
// real pty while chosen calls fail on demand.
class FaultySyscalls : public TermiosSyscalls
{
public:
  int open_errno = 0;
  int lock_exclusive_errno = 0;
  int set_exclusive_errno = 0;
  int get_attributes_errno = 0;
  int set_attributes_errno = 0;
  int flush_input_errno = 0;
  bool serial_get_ok = false;
  mutable unsigned int serial_set_flags = 0;
  mutable int serial_set_count = 0;
  mutable int unlock_count = 0;
  mutable int claim_count = 0;
  mutable int clear_count = 0;
  mutable std::size_t read_at = 0;
  std::vector<std::pair<ssize_t, int>> reads;
  mutable std::size_t write_at = 0;
  std::vector<std::pair<ssize_t, int>> writes;

  int open_port(const char *path, int flags) const noexcept override
  {
    if (open_errno != 0) {
      errno = open_errno;
      return -1;
    }
    return TermiosSyscalls::open_port(path, flags);
  }

  int lock_exclusive(int fd) const noexcept override
  {
    if (lock_exclusive_errno != 0) {
      errno = lock_exclusive_errno;
      return -1;
    }
    return TermiosSyscalls::lock_exclusive(fd);
  }

  int set_exclusive(int fd, bool exclusive) const noexcept override
  {
    if (set_exclusive_errno != 0) {
      errno = set_exclusive_errno;
      return -1;
    }
    if (exclusive) {
      ++claim_count;
    } else {
      ++clear_count;
    }
    return TermiosSyscalls::set_exclusive(fd, exclusive);
  }

  int unlock_exclusive(int fd) const noexcept override
  {
    ++unlock_count;
    return TermiosSyscalls::unlock_exclusive(fd);
  }

  int get_attributes(int fd, termios *attributes) const noexcept override
  {
    if (get_attributes_errno != 0) {
      errno = get_attributes_errno;
      return -1;
    }
    return TermiosSyscalls::get_attributes(fd, attributes);
  }

  int set_attributes(int fd, int action, const termios *attributes) const noexcept override
  {
    if (set_attributes_errno != 0) {
      errno = set_attributes_errno;
      return -1;
    }
    return TermiosSyscalls::set_attributes(fd, action, attributes);
  }

  int flush_input(int fd) const noexcept override
  {
    if (flush_input_errno != 0) {
      errno = flush_input_errno;
      return -1;
    }
    return TermiosSyscalls::flush_input(fd);
  }

  // The request mirrors the POSIX ::ioctl signature, so the fake keeps unsigned long.
  // NOLINTNEXTLINE(runtime/int)
  int serial_ioctl(int fd, unsigned long request, void *data) const noexcept override
  {
#if defined(__linux__)
    if (request == TIOCGSERIAL && serial_get_ok) {
      return 0;
    }
    if (request == TIOCSSERIAL) {
      ++serial_set_count;
      serial_set_flags = static_cast<struct serial_struct *>(data)->flags;
      return 0;
    }
#endif
    return TermiosSyscalls::serial_ioctl(fd, request, data);
  }

  ssize_t read_bytes(int fd, void *buffer, std::size_t capacity) const noexcept override
  {
    if (read_at < reads.size()) {
      const std::pair<ssize_t, int> outcome = reads[read_at++];
      if (outcome.first < 0) {
        errno = outcome.second;
      }
      return outcome.first;
    }
    return TermiosSyscalls::read_bytes(fd, buffer, capacity);
  }

  ssize_t write_bytes(int fd, const void *data, std::size_t size) const noexcept override
  {
    if (write_at < writes.size()) {
      const std::pair<ssize_t, int> outcome = writes[write_at++];
      if (outcome.first < 0) {
        errno = outcome.second;
      }
      return outcome.first;
    }
    return TermiosSyscalls::write_bytes(fd, data, size);
  }
};

TEST(TermiosTransport, ConfiguresThePortForRawNonBlockingIo)
{
    Pty pty;
    termios initial = AttributesOf(pty.slave());
    initial.c_iflag |= IXOFF | IXANY;
    initial.c_cflag |= CSTOPB;
    ASSERT_EQ(tcsetattr(pty.slave(), TCSANOW, &initial), 0);
    TermiosTransport transport(OptionsFor(pty));

    const termios attributes = AttributesOf(pty.slave());
    EXPECT_EQ(attributes.c_lflag & ICANON, 0u);
    EXPECT_EQ(attributes.c_lflag & ECHO, 0u);
    EXPECT_EQ(attributes.c_iflag & (IXON | IXOFF | IXANY), 0u);
    EXPECT_EQ(attributes.c_iflag & ICRNL, 0u);
    EXPECT_EQ(attributes.c_cflag & CSIZE, CS8);
    EXPECT_EQ(attributes.c_cflag & CSTOPB, 0u);
    EXPECT_EQ(attributes.c_cc[VMIN], 1);
    EXPECT_EQ(attributes.c_cc[VTIME], 0);
}

// Bytes the board sent before the open, such as HELLOs from the boot the
// open reset, must not greet the session: the constructor discards them.
TEST(TermiosTransport, DiscardsPendingInputOnOpen)
{
    Pty pty;
    const std::uint8_t stale[] = {0x01, 0x02, 0x03};
    ASSERT_EQ(::write(pty.master(), stale, sizeof stale),
        static_cast<ssize_t>(sizeof stale));
    TermiosTransport transport(OptionsFor(pty));

    std::uint8_t buffer[8]{};
    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kWouldBlock}));
}

TEST(TermiosTransport, AppliesTheBaudRate)
{
    Pty pty;
    TermiosOptions options = OptionsFor(pty);
    options.baud = 115200;
    TermiosTransport transport(options);

    termios attributes = AttributesOf(pty.slave());
    EXPECT_EQ(cfgetospeed(&attributes), B115200);
    EXPECT_EQ(cfgetispeed(&attributes), B115200);
}

TEST(TermiosTransport, SetsHupclWhenRequested)
{
    Pty pty;
    TermiosOptions options = OptionsFor(pty);
    options.hupcl = true;
    TermiosTransport transport(options);

    const termios attributes = AttributesOf(pty.slave());
    EXPECT_NE(attributes.c_cflag & HUPCL, 0u);
}

TEST(TermiosTransport, ClearsHupclWhenDisabled)
{
    Pty pty;
    termios initial = AttributesOf(pty.slave());
    initial.c_cflag |= HUPCL;
    ASSERT_EQ(tcsetattr(pty.slave(), TCSANOW, &initial), 0);
    TermiosOptions options = OptionsFor(pty);
    options.hupcl = false;
    TermiosTransport transport(options);

    const termios attributes = AttributesOf(pty.slave());
    EXPECT_EQ(attributes.c_cflag & HUPCL, 0u);
}

TEST(TermiosTransport, ReadsWhatThePeerWrites)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    const std::uint8_t outgoing[] = {0x01, 0x02, 0x03};
    ASSERT_EQ(::write(pty.master(), outgoing, sizeof outgoing),
        static_cast<ssize_t>(sizeof outgoing));
    std::uint8_t buffer[8]{};

    const IoResult result = transport.read(buffer, sizeof buffer);

    ASSERT_EQ(result, (IoResult{3, IoStatus::kOk}));
    EXPECT_EQ(std::vector<std::uint8_t>(buffer, buffer + result.bytes),
    (std::vector<std::uint8_t>{0x01, 0x02, 0x03}));
}

TEST(TermiosTransport, SplitsAReadAtTheCapacity)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    const std::uint8_t outgoing[] = {0x01, 0x02, 0x03, 0x04, 0x05};
    ASSERT_EQ(::write(pty.master(), outgoing, sizeof outgoing),
        static_cast<ssize_t>(sizeof outgoing));
    std::uint8_t buffer[2]{};

    const IoResult first = transport.read(buffer, sizeof buffer);
    ASSERT_EQ(first, (IoResult{2, IoStatus::kOk}));
    EXPECT_EQ(std::vector<std::uint8_t>(buffer, buffer + first.bytes),
    (std::vector<std::uint8_t>{0x01, 0x02}));

    const IoResult second = transport.read(buffer, sizeof buffer);
    ASSERT_EQ(second, (IoResult{2, IoStatus::kOk}));
    EXPECT_EQ(std::vector<std::uint8_t>(buffer, buffer + second.bytes),
    (std::vector<std::uint8_t>{0x03, 0x04}));
}

TEST(TermiosTransport, ReportsWouldBlockWhenTheLinkHasNoData)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    std::uint8_t buffer[4]{};

    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kWouldBlock}));
}

TEST(TermiosTransport, WritesWhatThePeerReads)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    const std::uint8_t outgoing[] = {0x11, 0x22, 0x33};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{3, IoStatus::kOk}));

    std::uint8_t received[8]{};
    ASSERT_EQ(::read(pty.master(), received, sizeof received),
        static_cast<ssize_t>(sizeof outgoing));
    EXPECT_EQ(std::vector<std::uint8_t>(received, received + sizeof outgoing),
    (std::vector<std::uint8_t>{0x11, 0x22, 0x33}));
}

TEST(TermiosTransport, ReportsClosedAfterThePeerHangsUp)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    std::uint8_t buffer[4]{};
    pty.close_master();

    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kClosed}));
    EXPECT_EQ(transport.write(buffer, 1), (IoResult{0, IoStatus::kClosed}));
}

// The descriptor is what the receive path waits on, so it must be the open
// port's own and must stop existing the moment the port closes: a stale
// number would be watched and would wake on somebody else's readiness.
TEST(TermiosTransport, ReportsTheDescriptorOfTheOpenPort)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));

    const int fd = transport.native_handle();

    ASSERT_GE(fd, 0) << "an open port has a descriptor";
    ASSERT_EQ(::write(pty.master(), "x", 1), 1);
    pollfd watch{fd, POLLIN, 0};
    EXPECT_EQ(::poll(&watch, 1, 1000), 1) << "the port's own descriptor turns readable";
    EXPECT_NE(watch.revents & POLLIN, 0);
}

TEST(TermiosTransport, ReportsNoDescriptorOnceClosed)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    ASSERT_GE(transport.native_handle(), 0);

    transport.close();

    EXPECT_EQ(transport.native_handle(), -1) << "a closed port must not hand out its old number";
}

TEST(TermiosTransport, CloseEndsTheLinkAndIsIdempotent)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    std::uint8_t buffer[4]{};

    transport.close();

    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kClosed}));
    EXPECT_EQ(transport.write(buffer, 1), (IoResult{0, IoStatus::kClosed}));
    transport.close();
}

TEST(TermiosTransport, RejectsAZeroCapacityRead)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    std::uint8_t buffer[4]{};

    EXPECT_THROW(transport.read(buffer, 0), std::invalid_argument);
}

TEST(TermiosTransport, RejectsAZeroLengthWrite)
{
    Pty pty;
    TermiosTransport transport(OptionsFor(pty));
    const std::uint8_t buffer[1]{};

    EXPECT_THROW(transport.write(buffer, 0), std::invalid_argument);
}

TEST(TermiosTransport, RejectsAnUnsupportedBaudRate)
{
    Pty pty;
    TermiosOptions options = OptionsFor(pty);
    options.baud = 12345;

    try {
    TermiosTransport transport(options);
    FAIL() << "a baud rate without a termios constant must be rejected";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("12345"), std::string::npos);
    }
}

TEST(TermiosTransport, ListsEverySupportedBaudRateAscending)
{
    const std::vector<int> bauds = supported_bauds();
    ASSERT_FALSE(bauds.empty());
    EXPECT_TRUE(std::is_sorted(bauds.begin(), bauds.end()));
    EXPECT_NE(std::find(bauds.begin(), bauds.end(), 115200), bauds.end());
}

TEST(TermiosTransport, RejectsAPortThatCannotBeOpened)
{
    TermiosOptions options;
    options.port = "/nonexistent/r2s-test-port";

    try {
    TermiosTransport transport(options);
    FAIL() << "a port that cannot be opened must be reported";
    } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find(options.port), std::string::npos);
    }
}

// A pty refuses TIOCGSERIAL, so this covers only that the refused request
// leaves the port usable; the latency effect itself needs a real adapter.
TEST(TermiosTransport, KeepsAPortThatRejectsLowLatencyUsable)
{
    Pty pty;
#if defined(__linux__)
    struct serial_struct settings
  {
    };
    ASSERT_NE(::ioctl(pty.slave(), TIOCGSERIAL, &settings), 0)
        << "this test needs a pty that rejects TIOCGSERIAL";
#endif
    TermiosOptions options = OptionsFor(pty);
    options.low_latency = true;
    TermiosTransport transport(options);

    const std::uint8_t outgoing[] = {0x5a};
    ASSERT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{1, IoStatus::kOk}));

    std::uint8_t received[1]{};
    ASSERT_EQ(::read(pty.master(), received, sizeof received), 1);
    EXPECT_EQ(received[0], 0x5a);
}

TEST(TermiosTransport, KeepsAPortWithLowLatencyDisabledUsable)
{
    Pty pty;
    TermiosOptions options = OptionsFor(pty);
    options.low_latency = false;
    TermiosTransport transport(options);

    const std::uint8_t outgoing[] = {0x5a};
    ASSERT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{1, IoStatus::kOk}));

    std::uint8_t received[1]{};
    ASSERT_EQ(::read(pty.master(), received, sizeof received), 1);
    EXPECT_EQ(received[0], 0x5a);
}

TEST(TermiosTransport, ReportsUnreadablePortSettings)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.get_attributes_errno = ENOTTY;
    TermiosOptions options = OptionsFor(pty);

    try {
    TermiosTransport transport(options, syscalls);
    FAIL() << "settings that cannot be read must be reported";
    } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("cannot read the settings of"), std::string::npos);
    EXPECT_NE(std::string(error.what()).find(options.port), std::string::npos);
    }
}

// A non-terminal opens and locks, but exclusive mode is a terminal's own,
// so the port is refused here by intent instead of failing at configuration.
TEST(TermiosTransport, RefusesANonTerminalPort)
{
    TermiosOptions options;
    options.port = "/dev/null";

    try {
    TermiosTransport transport(options);
    FAIL() << "a device without terminal settings must be reported";
    } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("cannot set exclusive mode on"), std::string::npos);
    EXPECT_NE(std::string(error.what()).find(options.port), std::string::npos);
    }
}

TEST(TermiosTransport, RejectsAnUnconfigurablePort)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.set_attributes_errno = EINVAL;
    TermiosOptions options = OptionsFor(pty);

    try {
    TermiosTransport transport(options, syscalls);
    FAIL() << "settings that cannot be applied must be reported";
    } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("cannot configure"), std::string::npos);
    EXPECT_NE(std::string(error.what()).find(options.port), std::string::npos);
    }
}

TEST(TermiosTransport, ReportsAPortWhoseInputCannotBeFlushed)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.flush_input_errno = EIO;
    TermiosOptions options = OptionsFor(pty);

    try {
    TermiosTransport transport(options, syscalls);
    FAIL() << "input that cannot be flushed must be reported";
    } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("cannot flush"), std::string::npos);
    EXPECT_NE(std::string(error.what()).find(options.port), std::string::npos);
    }
}

#if defined(__linux__)
TEST(TermiosTransport, RequestsLowLatencyWhenTheDriverOffersIt)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.serial_get_ok = true;
    TermiosOptions options = OptionsFor(pty);
    TermiosTransport transport(options, syscalls);

    EXPECT_EQ(syscalls.serial_set_count, 1);
    EXPECT_NE(syscalls.serial_set_flags & static_cast<unsigned int>(ASYNC_LOW_LATENCY), 0u);

    const std::uint8_t outgoing[] = {0x5a};
    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{1, IoStatus::kOk}));
}
#endif

TEST(TermiosTransport, ReadRetriesAfterAnInterruptedRead)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.reads.emplace_back(-1, EINTR);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x01, 0x02};
    ASSERT_EQ(::write(pty.master(), outgoing, sizeof outgoing),
        static_cast<ssize_t>(sizeof outgoing));
    std::uint8_t buffer[8]{};

    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{2, IoStatus::kOk}));
    EXPECT_EQ(buffer[0], 0x01);
    EXPECT_EQ(buffer[1], 0x02);
}

TEST(TermiosTransport, ReportsAnIoErrorReadAsClosed)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.reads.emplace_back(-1, EIO);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    std::uint8_t buffer[4]{};

    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kClosed}));
    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kClosed}));
}

TEST(TermiosTransport, ReportsAnUnknownReadErrnoAsAnError)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.reads.emplace_back(-1, EBADF);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    std::uint8_t buffer[4]{};

    EXPECT_EQ(transport.read(buffer, sizeof buffer), (IoResult{0, IoStatus::kError}));
}

TEST(TermiosTransport, WriteRetriesAfterAnInterruptedWrite)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.writes.emplace_back(-1, EINTR);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x11, 0x22};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{2, IoStatus::kOk}));

    std::uint8_t received[8]{};
    ASSERT_EQ(::read(pty.master(), received, sizeof received),
        static_cast<ssize_t>(sizeof outgoing));
    EXPECT_EQ(received[0], 0x11);
    EXPECT_EQ(received[1], 0x22);
}

TEST(TermiosTransport, ReturnsWouldBlockWhenTheWriteAcceptsNothing)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.writes.emplace_back(0, 0);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x11};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kWouldBlock}));
}

TEST(TermiosTransport, ReturnsWouldBlockOnALinkWithNoRoom)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.writes.emplace_back(-1, EAGAIN);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x11};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kWouldBlock}));
}

TEST(TermiosTransport, ReportsAnIoErrorWriteAsClosed)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.writes.emplace_back(-1, EIO);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x11};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kClosed}));
    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kClosed}));
}

TEST(TermiosTransport, ReportsAnUnknownWriteErrnoAsAnError)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.writes.emplace_back(-1, EBADF);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x11};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kError}));
}

TEST(TermiosTransport, ReportsABrokenPipeWriteAsClosed)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.writes.emplace_back(-1, EPIPE);
    TermiosTransport transport(OptionsFor(pty), syscalls);
    const std::uint8_t outgoing[] = {0x11};

    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kClosed}));
    EXPECT_EQ(transport.write(outgoing, sizeof outgoing), (IoResult{0, IoStatus::kClosed}));
}

// A second transport on the same slave is refused while the first holds it,
// and succeeds once the first closes. The TIOCEXCL half shows as a raw open
// failing with EBUSY, except for root, which bypasses it; the flock half
// holds for everyone, including root.
TEST(TermiosTransport, RefusesASecondOpenWhileTheFirstHoldsThePort)
{
    Pty pty;
    TermiosTransport first(OptionsFor(pty));

    if (::geteuid() != 0) {
      errno = 0;
      const int raw = ::open(pty.name().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
      EXPECT_EQ(raw, -1) << "TIOCEXCL must refuse a raw second open";
      EXPECT_EQ(errno, EBUSY);
      if (raw >= 0) {
        ::close(raw);
      }
    }

    try {
      TermiosTransport second(OptionsFor(pty));
      FAIL() << "a port another transport holds must be refused";
    } catch (const std::runtime_error & error) {
      EXPECT_EQ(std::string(error.what()), BusyMessage(pty.name()));
    }

    first.close();
    TermiosTransport third(OptionsFor(pty));
    EXPECT_GE(third.native_handle(), 0) << "the port opens again after the first closes";
}

// An open failing with EBUSY means another program holds the port, not a
// missing device: the error says what holds it and that the bridge retries.
TEST(TermiosTransport, ReportsAPortHeldByAnotherProgram)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.open_errno = EBUSY;
    TermiosOptions options = OptionsFor(pty);

    try {
      TermiosTransport transport(options, syscalls);
      FAIL() << "a port another program holds must be reported as busy";
    } catch (const std::runtime_error & error) {
      EXPECT_EQ(std::string(error.what()), BusyMessage(options.port));
    }
}

// A lock failing any other way is a broken port, not a busy one: the
// error names the port and the system error instead of the busy message.
TEST(TermiosTransport, ReportsAnUnusableLock)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.lock_exclusive_errno = EIO;
    TermiosOptions options = OptionsFor(pty);

    try {
      TermiosTransport transport(options, syscalls);
      FAIL() << "a port that cannot be locked must be reported";
    } catch (const std::runtime_error & error) {
      EXPECT_NE(std::string(error.what()).find("cannot lock"), std::string::npos);
      EXPECT_NE(std::string(error.what()).find(options.port), std::string::npos);
    }
    EXPECT_EQ(syscalls.unlock_count, 0);
    EXPECT_EQ(syscalls.clear_count, 0);
}

// A lock failing with EWOULDBLOCK is the same busy port through the other
// half: the error matches the one an EBUSY open reports.
TEST(TermiosTransport, ReportsALockedPortAsBusy)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.lock_exclusive_errno = EWOULDBLOCK;
    TermiosOptions options = OptionsFor(pty);

    try {
      TermiosTransport transport(options, syscalls);
      FAIL() << "a port another program locked must be reported as busy";
    } catch (const std::runtime_error & error) {
      EXPECT_EQ(std::string(error.what()), BusyMessage(options.port));
    }
}

// A contender refused at the lock releases nothing: it never locked, so
// no unlock runs, and it never claimed, so no clear runs that could lift
// a holder's exclusive flag.
TEST(TermiosTransport, LeavesTheHoldersGuardAloneWhenTheLockFails)
{
    Pty pty;
    FaultySyscalls syscalls;
    syscalls.lock_exclusive_errno = EWOULDBLOCK;
    TermiosOptions options = OptionsFor(pty);

    try {
      TermiosTransport contender(options, syscalls);
      FAIL() << "a port another program locked must be refused";
    } catch (const std::runtime_error & error) {
      EXPECT_EQ(std::string(error.what()), BusyMessage(options.port));
    }
    EXPECT_EQ(syscalls.claim_count, 0);
    EXPECT_EQ(syscalls.unlock_count, 0);
    EXPECT_EQ(syscalls.clear_count, 0)
      << "a contender that never claimed must never clear";
}

// Dying by scope exit releases the guard the same way close() does: the
// destructor runs the shared release, so a dropped transport never wedges
// the port. The claim count also pins the ioctl wiring where the raw-open
// half of the double-open test self-skips for root.
TEST(TermiosTransport, ReleasesTheGuardWhenTheTransportDiesUnclosed)
{
    Pty pty;
    FaultySyscalls syscalls;
    {
      TermiosTransport transport(OptionsFor(pty), syscalls);
      EXPECT_EQ(syscalls.claim_count, 1) << "construction claims exclusive mode";
    }
    EXPECT_EQ(syscalls.unlock_count, 1);
    EXPECT_EQ(syscalls.clear_count, 1);
    TermiosTransport reopened(OptionsFor(pty));
    EXPECT_GE(reopened.native_handle(), 0) << "the port opens again after the destructor ran";
}

// A seam that counts the read syscalls, so the buffering test tells one
// read(2) from one framer byte.
class CountingSyscalls : public TermiosSyscalls
{
public:
  mutable int read_bytes_calls = 0;
  ssize_t read_bytes(int fd, void *buffer, std::size_t capacity) const noexcept override
  {
    ++read_bytes_calls;
    return TermiosSyscalls::read_bytes(fd, buffer, capacity);
  }
};

// The MCU framer asks for one byte at a time, so every byte cost a read(2).
// The seam buffers one syscall into many framer bytes instead: 4 KB of
// valid heartbeat frames costs about ten reads, not four thousand.
TEST(TermiosReadBuffering, Serves4KBytesInAboutTenReads)
{
    Pty pty;
    CountingSyscalls syscalls;
    TermiosTransport transport(OptionsFor(pty), syscalls);
    test::ManualClock clock;
    FrameReader reader(transport, clock);
    std::vector<std::uint8_t> flood;
    for (int i = 0; i < 300; ++i) {
    std::vector<std::uint8_t> decoded{0x04u, static_cast<std::uint8_t>(i)};
    decoded.insert(decoded.end(), 8u, 0x00u);
    const std::uint16_t crc = r2s_crc16_update_buf(
      R2S_CRC16_INIT, decoded.data(), static_cast<std::uint16_t>(decoded.size()));
    decoded.push_back(static_cast<std::uint8_t>(crc & 0xFFu));
    decoded.push_back(static_cast<std::uint8_t>(crc >> 8u));
    r2s_rcobs_encoder_t encoder{};
    r2s_rcobs_encoder_init(&encoder);
    std::uint8_t chunk[R2S_RCOBS_MAX_EMIT]{};
    for (const std::uint8_t byte : decoded) {
      const std::uint8_t produced = r2s_rcobs_encode_byte(&encoder, byte, chunk);
      flood.insert(flood.end(), chunk, chunk + produced);
    }
    flood.insert(flood.end(), chunk, chunk + r2s_rcobs_encode_end(&encoder, chunk));
    flood.push_back(0x00u);
    }
    ASSERT_GE(flood.size(), 4096u) << "the flood covers 4 KB of wire";
    std::size_t offset = 0;
    while (offset < flood.size()) {
    const ssize_t done =
      ::write(pty.master(), flood.data() + offset, flood.size() - offset);
    ASSERT_GT(done, 0) << "the pty takes the flood";
    offset += static_cast<std::size_t>(done);
    }
    Frame frame;
    int frames = 0;
    while (reader.poll(frame)) {
    ++frames;
    reader.release();
    }
    EXPECT_EQ(frames, 300);
    EXPECT_LE(syscalls.read_bytes_calls, 10) << "4 KB costs about ten reads, not one per byte";
}

}  // namespace
}  // namespace r2s_bridge
