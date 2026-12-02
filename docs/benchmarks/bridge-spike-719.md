# Bridge idle spike: floor, profile, executor, USB latency

Ticket #719, after #703 and #718. The bridge idles at about 0.3% of a
core; this spike asks how much lower it could go, what the rest is, whether
the callback-group events executor helps, and what USB-serial latency costs.
It ships no change to the bridge: the harness lives under
`benchmark/bridge/`, the numbers below come from it, and each
recommendation that pays is its own ticket.

Run it with `make bench-floor`, `make bench-profile`,
`make bench-executor` and `make bench-usb PORT=...`. Every figure below is
`utime + stime` over the window unless named otherwise, on the Jazzy dev
image, Fast DDS unless named otherwise. The 10 Hz case from
[bridge-idle-cpu](bridge-idle-cpu.md) is the standing comparison.

## 1. The floor

`make bench-floor` spins one bare rclcpp node (no publishers, no
subscriptions, no timers: `benchmark/bridge/bench_pkg/src/empty_node.cpp`)
and reads its CPU the same way `idle_cpu.py` reads the bridge, per RMW,
each RMW in its own process. Thirty-second windows:

| RMW | empty | bridge idle | delta | bridge 10 Hz |
| --- | --- | --- | --- | --- |
| Fast DDS | 0.07% (0.0 wakeups/s) | 0.23% (5.9/s) | +0.16 | 0.80% (22.3/s) |
| Cyclone DDS | 0.03% (0.0/s) | 0.23% (5.9/s) | +0.20 | 0.87% (22.2/s) |
| Zenoh | 0.10% (0.0/s) | 0.27% (5.7/s) | +0.17 | 0.80% (21.9/s) |

The bridge sits about two tenths above a bare node, on every RMW. The
empty rows differ between RMWs in the second decimal with zero wakeups in
all three, which reads as discovery settling inside the window rather than
an RMW gap. The idle wakeups are the tickless timer's due work from #718:
two heartbeats each way, the 1 Hz diagnostics report, and the time-sync
PINGs behind them.

Recommendation: nothing to file. The floor is the executor plus the RMW
baseline; the bridge's two tenths above it are its six wakeups a second.
Pushing idle lower means fewer wakeups, not less CPU per wakeup, and the
wakeups left are the protocol's own heartbeat and diagnostics.

## 2. Where the rest goes

`make bench-profile` traces one idle minute with an strace extracted from
the distro packages into the build directory (the image ships no profiler
and `perf_event` is closed to us), then keeps the steady window past the
settle. Times are wall time per syscall, so they overstate the cost
rather than split it; the relative order is what the write-up reads:

| syscall | total | calls |
| --- | --- | --- |
| futex | 1.517 s | 1015 |
| clock_gettime | 0.171 s | 6442 |
| read | 0.050 s | 2172 |
| gettimeofday | 0.047 s | 1838 |
| write | 0.005 s | 151 |
| sendto | 0.003 s | 33 |

The waits dominate: futex sleeps in the RMW and the executor account for
nearly all of the 1.8 syscall seconds, and the clock reads are the
time-sync and deadline bookkeeping around them. The trace names 18 threads
in the bridge process; all but two belong to Fast DDS (`dds.udp.*`,
`dds.shm.*`, `dds.ev.0`, `dds.asyn.0.0`), the remaining two the bridge
executor and its `bridge-ust` tracer thread. The 326 wakeups/s the traced
run reports is the tracer's own artifact (two stops per syscall); the
untraced figure is the 5.9/s in the table above.

Recommendation: nothing to file. Idle cost is waits inside the RMW, not
work in the bridge; the bridge's share is the six timer ticks a second
from #718.

## 3. The executor

EventsCBGExecutor ships in rclcpp's own namespace on this tree's Jazzy
sync (`rclcpp::executors::EventsCBGExecutor`, rclcpp 28.1.22, verified by
grep in the image), in rclcpp from Lyrical on (per the Lyrical release
notes, not verified here: this spike ran in the Jazzy image only), and as
`cm_executors` 0.9.1 for older Jazzy syncs. Upstream's rolling branch
notes the work is merged into rclcpp and keeps the repository as a
historical reference (likewise read, not built). No benchmark pin was
needed: the benchmark uses what the image ships, and records it here.

`make bench-executor` loads the shipped `r2s_bridge::Bridge` component
from the bridge build in a standalone main
(`benchmark/bridge/bench_pkg/src/executor_bridge.cpp`, never by editing
`main.cpp`) and spins it with one thread: `single` is the
single-threaded executor, the shipped behavior and the baseline, while
`events` is EventsCBGExecutor with one thread. One thread keeps the link
table and the session poll on the single-threaded contract they rely on
after #726. Putting every bridge callback in one mutually exclusive group
instead would need bridge changes (the groups are wired inside the node),
so the spike measures the one-thread configuration and says so.

Twenty-second CPU windows, fifty publish-to-echo samples at 2 Hz:

| executor | idle | 10 Hz | p50 | p99 |
| --- | --- | --- | --- | --- |
| single (standalone main) | 0.25% (6.0/s) | 0.95% (25.2/s) | 3.19 ms | 5.57 ms |
| events, 1 thread | 0.25% (6.0/s) | 1.00% (30.7/s) | 499.92 ms | 501.99 ms |
| shipped binary (reference) | 0.20% (6.2/s) | | | |

The standalone main matches the shipped binary within run-to-run noise
(0.25% against 0.20% idle, p50 3.19 ms against the 2.56 to 3.02 ms in
[bridge-idle-cpu](bridge-idle-cpu.md)), so the loader path is sound and
the rows compare executors rather than mains. CPU is unchanged under the
events executor, but host-to-MCU latency regresses by two orders of
magnitude: p50 and p99 sit on the 500 ms heartbeat period, which is the
timer backstop doing the transmit instead of the arrival kick. The
subscription callback evidently still runs (the echo comes back, so the
message reaches the scheduler), but the arrival-driven wakeup, the kick
waitable, the subscription event, or all three, does not wake the events
loop; only the next timer tick moves the transmit.

The `cm_executors` claim is confirmed as a documented upstream known
bug: under constant overload the events bag log keeps growing (noted in
the project's README). The iRobot events-queue note corroborates the
mechanism, saying the queue performs no size checks. This spike never
approaches constant overload, so it does not reproduce it; it matters
only if the bridge ever adopts the executor.

Recommendation: filed as #765. Do not adopt EventsCBGExecutor until the
500 ms transmit stall is root-caused (likely the waitable or event wakeup
path, not the timer) and the round trip matches `single` on the same
tree; the follow-up also settles whether an upstream cap on the log has
landed in rclcpp's merged version. CPU is not a reason to switch: idle
and 10 Hz are unchanged.

## 4. USB-serial latency

The bridge already requests `ASYNC_LOW_LATENCY` (`low_latency`, default
true). The hardware run is the maintainer's: flash
`benchmark/bridge/usb_echo/usb_echo.ino` (echoes `/cmd_vel` to
`/echo_vel`, the same exchange the pty latency probe times), then run
`make bench-usb PORT=...` once per `LOW_LATENCY` setting on each adapter
under test. Each row reports whether the flag sticks on the port (read
back with `TIOCGSERIAL` before the bridge starts and after it stops, since
the bridge opens the port exclusively), the FTDI `latency_timer` sysfs
value where the chip is FTDI, and the publish-to-echo p50/p99 over the
real port. Drivers without `TIOCGSERIAL` report the flag as unknown
instead of guessing; that includes every pty, so the script's report path
is smoke-tested but its numbers need hardware.

Recommendation: keep the default until the hardware rows exist; there is
no evidence to change it, and the flag is a no-op where the driver
rejects the ioctl.

## Reproduction

- `make bench-floor`: the table in section 1.
- `make bench-profile`: the table in section 2.
- `make bench-executor`: the table in section 3.
- `make bench-usb PORT=/dev/ttyUSB0 [LOW_LATENCY=false]`: one row of
  section 4 per setting; needs the echo sketch on the board.

The benchmark package (`benchmark/bridge/bench_pkg/`) builds into the
benchmark workspace and is never installed, released, or depended on.
`bridge/` is untouched by this spike.

## Tickets filed

- #765: root-cause the EventsCBGExecutor transmit stall before adopting
  it (section 3).
- #766: the component-load test passed on a destroyed node (below; closed by #767).

## Aside: a test that could not fail

While building the standalone main, the first version kept only the
node's base interface from the loader's temporary wrapper. The temporary
owned the full node, so the Bridge was destroyed at the semicolon and the
executor spun a zombie base: the node on the graph, no entities, no
traffic, no diagnostics. `test_component_load.cpp` used the same
temporary-based pattern and asserted only the node name, which a zombie
still carries, so it would have passed on a destroyed node. The benchmark
kept its wrapper alive (see the comment in `executor_bridge.cpp`); the
test gap was filed as #766 rather than fixed here, since this spike
changes nothing under `bridge/`. #767 has since fixed the test: it keeps
a named wrapper and asserts the loaded bridge publishes `/diagnostics`,
which closed #766.
