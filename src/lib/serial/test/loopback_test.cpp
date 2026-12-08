// pty loopback test for the vendored `serial` package — hardware-ladder §5 H0
// acceptance line: "a loopback test that opens a pty pair, writes/reads bytes, and
// shows `setTimeout` bounds a read on a silent port (cheapest proof the three
// rejected API gaps of `serial_driver`, §3b.3, are actually met)".
//
// The three gaps §3b.3 names against `serial_driver` 1.2.0 are `setTimeout`,
// raw-pointer `read`/`write` (it offers only vector I/O) and `available()`. Each is
// exercised below against the vendored library, over a real pty pair, so the proof is
// behavioural and not a header reading.
//
// The fourth thing asserted here is the CONTRACT §3b.3 says the hot-plug reconnect
// loops depend on: "That works because serial::Serial throws. Any replacement must
// preserve throwing semantics or the reconnect loop silently stops working." The
// hang-up case reproduces the exact device-disconnected throw the `mower_comms`
// reconnect loop catches.
//
// Not a product test and not shipped: BUILD_TESTING only, and it touches no ROS
// runtime — the library under test has none.

#define _DEFAULT_SOURCE 1

#include <gtest/gtest.h>

#include <serial/serial.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include <pty.h>
#include <unistd.h>

namespace {

constexpr uint32_t kBaud = 9600;  // a standard rate: the non-standard path reaches for
                                  // TIOCSSERIAL, which a pty does not implement

struct PtyPair {
  int master_fd = -1;
  int slave_fd = -1;
  std::string slave_path;

  PtyPair() {
    struct termios raw {};
    // Ask for a raw slave from the start. serial::Serial re-applies its own termios
    // in open() (it clears ICANON|ECHO|… and sets VMIN=0/VTIME=0); requesting raw
    // here means no line discipline can echo or translate bytes in the window before
    // open() gets there, so a byte-count mismatch below cannot be blamed on the tty.
    cfmakeraw(&raw);
    if (openpty(&master_fd, &slave_fd, nullptr, &raw, nullptr) != 0) {
      ADD_FAILURE() << "openpty failed: " << std::strerror(errno);
      return;
    }
    const char * name = ptsname(master_fd);
    if (name == nullptr) {
      ADD_FAILURE() << "ptsname failed: " << std::strerror(errno);
      return;
    }
    slave_path = name;
  }

  ~PtyPair() {
    if (master_fd >= 0) {
      ::close(master_fd);
    }
    if (slave_fd >= 0) {
      ::close(slave_fd);
    }
  }
};

// Wall-clock helper: the acceptance line is about a read being BOUNDED, so the test
// measures the bound rather than trusting that the call returned.
int64_t elapsed_ms(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now() - start).count();
}

}  // namespace

// H0 proof 1 + 2: bytes written through serial::Serial reach the other end of the pty,
// and bytes written at the other end come back through serial::Serial. Both directions
// use the raw-pointer signatures — `write(const uint8_t*, size_t)` and
// `read(uint8_t*, size_t)` — which is what every framing loop in the tree calls
// (§3b.3); `serial_driver` offers neither.
TEST(SerialPtyLoopback, WriteAndReadBytesRoundTrip) {
  PtyPair pty;
  ASSERT_GE(pty.master_fd, 0);

  serial::Serial port;
  port.setPort(pty.slave_path);
  port.setBaudrate(kBaud);
  auto to = serial::Timeout::simpleTimeout(500);
  port.setTimeout(to);
  port.open();
  ASSERT_TRUE(port.isOpen());
  std::printf("PTY pair: master fd %d, slave %s\n", pty.master_fd, pty.slave_path.c_str());

  // serial -> master
  const char outgoing[] = "HELLO";
  const size_t outgoing_len = sizeof(outgoing) - 1;
  const size_t written = port.write(reinterpret_cast<const uint8_t *>(outgoing), outgoing_len);
  ASSERT_EQ(written, outgoing_len);

  uint8_t got[16] = {};
  ssize_t from_serial = ::read(pty.master_fd, got, sizeof(got));
  ASSERT_EQ(from_serial, static_cast<ssize_t>(outgoing_len))
      << "master read failed: " << std::strerror(errno);
  std::printf("write(const uint8_t*, size_t) %zu bytes -> master read back %zd bytes: \"%.*s\"\n",
              written, from_serial, static_cast<int>(from_serial), got);
  EXPECT_EQ(std::memcmp(got, outgoing, outgoing_len), 0);

  // master -> serial
  const char incoming[] = "WORLD";
  const size_t incoming_len = sizeof(incoming) - 1;
  const ssize_t pushed = ::write(pty.master_fd, incoming, incoming_len);
  ASSERT_EQ(pushed, static_cast<ssize_t>(incoming_len));

  uint8_t buf[16] = {};
  const size_t n = port.read(buf, incoming_len);
  std::printf("master wrote %zd bytes -> read(uint8_t*, size_t) returned %zu bytes: \"%.*s\"\n",
              pushed, n, static_cast<int>(n), buf);
  ASSERT_EQ(n, incoming_len);
  EXPECT_EQ(std::memcmp(buf, incoming, incoming_len), 0);

  port.close();
}

// H0 proof 3: `setTimeout` bounds a read on a SILENT port. The read must return zero
// bytes — not block forever, not spin — and the elapsed time must track the timeout
// that was set, which is what makes it a bound and not an accident of scheduling.
// This is the gap §3b.3 marks "no" for `serial_driver`: "Our read loops depend on a
// bounded timeout to avoid blocking forever on a silent board."
TEST(SerialPtyLoopback, SetTimeoutBoundsReadOnSilentPort) {
  PtyPair pty;
  ASSERT_GE(pty.master_fd, 0);

  serial::Serial port;
  port.setPort(pty.slave_path);
  port.setBaudrate(kBaud);

  struct Case { uint32_t ms; };
  const Case cases[] = {{100}, {400}};
  int64_t previous_ms = 0;
  for (const Case & c : cases) {
    auto to = serial::Timeout::simpleTimeout(c.ms);
    port.setTimeout(to);
    port.open();
    ASSERT_TRUE(port.isOpen());

    uint8_t buf[16] = {};
    const auto start = std::chrono::steady_clock::now();
    const size_t n = port.read(buf, sizeof(buf));  // nothing is ever written: silent port
    const int64_t took = elapsed_ms(start);

    std::printf("setTimeout(simpleTimeout(%u ms)) on a silent port -> read returned %zu bytes "
                "in %lld ms\n", c.ms, n, static_cast<long long>(took));
    EXPECT_EQ(n, 0u) << "a silent port must yield no bytes";
    // Bounded: it must not block past the timeout by more than a scheduling margin.
    EXPECT_LT(took, static_cast<int64_t>(c.ms) + 250)
        << "read was NOT bounded by setTimeout";
    // And the bound is the one that was asked for, not a constant: the second case
    // must wait materially longer than the first.
    EXPECT_GE(took, static_cast<int64_t>(c.ms) - 20)
        << "read returned before the timeout it was given";
    if (c.ms == 400) {
      EXPECT_GT(took, previous_ms + 100)
          << "the bound did not move when setTimeout moved";
    }
    previous_ms = took;
    port.close();
  }
}

// H0 proof 4: `available()` — the third gap §3b.3 says `serial_driver` has "no
// equivalent" for. hoverboard.cpp and vesc_interface.cpp call it before reading.
TEST(SerialPtyLoopback, AvailableReflectsBufferedBytes) {
  PtyPair pty;
  ASSERT_GE(pty.master_fd, 0);

  serial::Serial port;
  port.setPort(pty.slave_path);
  port.setBaudrate(kBaud);
  auto to = serial::Timeout::simpleTimeout(500);
  port.setTimeout(to);
  port.open();
  ASSERT_TRUE(port.isOpen());

  const char bytes[] = "abc";
  ASSERT_EQ(::write(pty.master_fd, bytes, sizeof(bytes) - 1), static_cast<ssize_t>(sizeof(bytes) - 1));
  // Give the pty a moment to carry the bytes across rather than racing them.
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const size_t avail = port.available();
  std::printf("available() after %zu bytes written on the master -> %zu\n",
              sizeof(bytes) - 1, avail);
  EXPECT_GE(avail, sizeof(bytes) - 1);

  // Read exactly the bytes we wrote, not `avail`: if the pty reported more buffered
  // than we pushed, asking for `avail` would block until the timeout and return short.
  uint8_t buf[8] = {};
  EXPECT_EQ(port.read(buf, sizeof(bytes) - 1), sizeof(bytes) - 1);
  port.close();
}

// H0 contract: the throwing I/O the hot-plug reconnect loops rely on. What the loops
// actually depend on, read from `mower_comms.cpp`'s reconnect block: `isOpen()` only
// guards the RE-OPEN path; the read is wrapped in its own `try` and any
// `std::exception` closes the port and retries. So a read on a live-but-silent port
// must NOT throw (it returns short — the timeout proof above), and a read once the
// link is gone MUST throw. Both halves are asserted here.
TEST(SerialPtyLoopback, ReadThrowsRatherThanSilentlyStalling) {
  PtyPair pty;
  ASSERT_GE(pty.master_fd, 0);

  serial::Serial port;
  port.setPort(pty.slave_path);
  port.setBaudrate(kBaud);
  auto to = serial::Timeout::simpleTimeout(200);
  port.setTimeout(to);
  port.open();
  ASSERT_TRUE(port.isOpen());

  uint8_t buf[8] = {};
  // Live but silent: returns zero bytes, does not throw. Asserting this is what keeps
  // the timeout test above meaningful — a library that threw on every empty read would
  // "pass" a throwing test by accident while breaking every framing loop in the tree.
  EXPECT_EQ(port.read(buf, sizeof(buf)), 0u);

  port.close();
  EXPECT_THROW(port.read(buf, sizeof(buf)), serial::PortNotOpenedException);
  std::printf("read on a closed port threw serial::PortNotOpenedException\n");
}

TEST(SerialPtyLoopback, HangingUpThePeerThrowsDeviceDisconnected) {
  PtyPair pty;
  ASSERT_GE(pty.master_fd, 0);

  serial::Serial port;
  port.setPort(pty.slave_path);
  port.setBaudrate(kBaud);
  auto to = serial::Timeout::simpleTimeout(200);
  port.setTimeout(to);
  port.open();
  ASSERT_TRUE(port.isOpen());

  // The hot-plug case: the far end disappears. isOpen() still says true — that is
  // exactly why the reconnect loops cannot rely on the flag and must catch a throw.
  ::close(pty.master_fd);
  pty.master_fd = -1;

  // Measured, not assumed: on a hung-up pty the throw arrives as serial::IOException
  // with errno 5 (EIO) from the TIOCINQ ioctl inside Serial::SerialImpl::available(),
  // which read() calls on its inter-byte path — NOT as the "device reports readiness
  // to read" SerialException, which is the shape for a device that stays open but
  // returns nothing. Both derive from std::exception, which is what the tree's
  // `catch (std::exception &e)` clauses catch, so the reconnect contract holds either
  // way; the distinction is recorded here because a future reader will otherwise
  // expect the wrong class.
  uint8_t buf[8] = {};
  bool threw = false;
  try {
    port.read(buf, sizeof(buf));
  } catch (const serial::IOException & e) {
    threw = true;
    std::printf("peer hang-up: isOpen() still %s, read threw serial::IOException: %s\n",
                port.isOpen() ? "true" : "false", e.what());
  } catch (const serial::SerialException & e) {
    threw = true;
    std::printf("peer hang-up: isOpen() still %s, read threw serial::SerialException: %s\n",
                port.isOpen() ? "true" : "false", e.what());
  }
  EXPECT_TRUE(threw) << "a hung-up peer must produce a throw, not a silent zero-byte read";
  port.close();
}

TEST(SerialPtyLoopback, OpeningAnAbsentPathThrowsInsteadOfReturning) {
  // board task-61 (the one serial-side test H2 carries). The hot-plug reconnect loops in the
  // tree — xesc's own rx thread is the closest — do not check for the device first; they
  // `setPort()`/`open()` inside a try and let the throw route them. If an absent path
  // returned quietly instead, `isOpen()` would be true, the loop would proceed, and every
  // read would then fail somewhere less legible. So the absent-path case is the first half
  // of the same contract the hang-up case pins, and it is the half no test in this file
  // covered: all five existing cases open something that exists.
  //
  // Path deliberately under a directory that does not exist, so no plausible host has it and
  // no permission error can stand in for the missing node (EACCES would be a different
  // finding, and this test would report the wrong errno if one did).
  serial::Serial port;
  port.setPort("/dev/serial-absent-probe-task61/nope");
  port.setBaudrate(kBaud);
  auto to = serial::Timeout::simpleTimeout(200);
  port.setTimeout(to);

  bool threw = false;
  try {
    port.open();
  } catch (const serial::IOException & e) {
    threw = true;
    std::printf("open on an absent path threw serial::IOException: %s\n", e.what());
  } catch (const serial::SerialException & e) {
    threw = true;
    std::printf("open on an absent path threw serial::SerialException: %s\n", e.what());
  }
  EXPECT_TRUE(threw) << "open() on an absent path returned quietly; the reconnect loops "
                        "that route on the throw would fall through to isOpen()==true";
  EXPECT_FALSE(port.isOpen()) << "a port that never opened must not report itself open";
}
