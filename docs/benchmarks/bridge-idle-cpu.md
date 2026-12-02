# Bridge idle CPU

Question: how much of one core does `r2s_bridge` burn while its link is
quiet, and does the receive path cost anything per byte that arrives? The
node used to sample the port on a wall timer, so an idle line still paid for
a poll pass a thousand times a second, and a byte waited for the next pass
before anything read it.

## Method

`make bench-bridge` runs `benchmark/bridge/run.sh`, which builds the bridge
and the posix firmware from the same tree, joins them with a pty pair, and
runs `benchmark/bridge/idle_cpu.py`. The firmware is told to publish nothing
(`--no-pub --no-echo --no-time-now --no-joints --no-log-text`), so the link
carries only the handshake and the heartbeats the bridge sends itself.

The script waits for `/diagnostics` to report a connected link, settles for
five seconds so the handshake burst and the first corrections land outside
the measurement, then reads the bridge's own `utime + stime` from
`/proc/<pid>/stat` twice over the run's window (thirty seconds unless
`run.sh --window` says otherwise). The row is that
difference over the wall time, as a percentage of one core. The same run then
repeats with the firmware publishing one Float32 on `battery` ten times a
second, which is the ticket's second case.

Nothing here judges a bound: the numbers are for the write-up, and a bound in
the script would read as a gate a slower host could not tell from a
regression. The protocol's own limits, which this page does not judge, are in
[message bounds](../message-bounds.md). The 10 Hz rows above move between runs on a shared host, so the
idle figure and the delta against it are what the write-up reads.

## Figures

Runs on one host, `utime + stime`, each row naming its window:

| Tree | idle | 10 Hz | delta | idle wakeups/s |
| --- | --- | --- | --- | --- |
| `master` at `fc1bf3b2`, 1 ms timer, 30 s | 13.53% | 12.80% | -0.73 | n/a |
| `master` at `fc1bf3b2`, 1 ms timer, 30 s | 10.50% | 13.87% | +3.37 | n/a |
| #703, wake on readiness, 10 ms timer, 30 s | 2.23% | 2.53% | +0.30 | n/a |
| #703, wake on readiness, 20 ms timer, 60 s | 1.15% | 1.45% | +0.30 | n/a |
| #703, wake on readiness, 100 ms timer, 30 s | 0.37% | 0.70% | +0.33 | n/a |
| `master` at `ca903391`, 20 ms timer, 30 s | 1.43% | 1.77% | +0.34 | 52.3 |
| #718, tickless one-shot timer, 30 s | 0.30% | 0.90% | +0.60 | 5.7 |

The 10 Hz case sits within a point of idle on the new tree, which is what the
ticket asks: forty bytes a second arrive as forty wakeups, and the work each
one costs is the frame it carries.

The tickless rows arm one timer for the next real deadline instead of
sampling on a period: idle wakes fall from the timer rate to the due work.
The 5.7 wakeups/s are the two heartbeats the timer sends, the two the MCU
sends in return, the 1 Hz diagnostics report, and the time-sync PINGs and
corrections behind them. Unsent bytes the port refused never arm the timer:
they ride the next readability or kick-driven transmit instead.

The 10 ms row is why the period is 20 ms and not 10: the merged tree reads
2.23% idle at 10 ms, above the ticket's 2%, while the pre-merge tree had read
1.77 to 1.87% at the same period. The bridge hot path is unchanged between
the two, so the write-up reads the move as host drift and takes the margin
instead of the estimate. The 100 ms row is a probe, not a candidate: it shows
the cost scales with the timer rate, which is what makes the period the dial.

Where the old 10% went, as the design predicted and the drop confirms:
`Router::poll` ran the route, service and action repairs, took from every
service and action endpoint, and served the pacer, once per millisecond. The
receive half was nearly free on an idle line, because the port answered
`kWouldBlock` on the first read. Removing the receive half from the timer and
slowing the timer to a period its own deadlines need (the shortest is the
500 ms heartbeat) is what moved the figure, not any change inside the receive
path itself.

## Outbound latency

Question: how long does a ROS message wait before the wire carries it? The
transmit half used to run on the same timer, so a publish on an idle link
waited up to one period before the pacer even saw it. The transmit path now
runs on arrival: the subscription and service callbacks kick it directly,
and a waker thread watches the raw rcl servers the executor cannot see and
kicks when a goal, cancel, result or service request lands. The timer still
runs the transmit as a backstop.

`make bench-latency` runs `benchmark/bridge/latency.sh`, which builds the
bridge and the posix firmware from the same tree, joins them with a pty
pair, and runs `benchmark/bridge/outbound_latency.py`. The probe publishes
fifty Twists on `/cmd_vel` two per second and matches each echo on
`/echo_vel` by its index; the figure is the publish-to-echo delay as
p50/p99. The link is idle between samples, so each one measures a wakeup
and not a queue.

| Tree | p50 | p99 |
| --- | --- | --- |
| #703, timer-only transmit, 20 ms timer | 19.71 ms | 21.03 ms |
| #703, kick on arrival, 20 ms timer | 3.02 ms | 33.51 ms |
| #703, kick on arrival, 20 ms timer | 2.82 ms | 5.25 ms |
| #703, kick on arrival, 20 ms timer | 2.82 ms | 5.71 ms |
| `master` at `ca903391`, kick on arrival, 20 ms timer | 2.88 ms | 5.15 ms |
| #718, tickless one-shot timer | 2.56 ms | 5.54 ms |

The timer-only row waits out the period first, which is the regression the
kick repairs: the median falls from a period to the wakeup's own cost. The
first kick row's p99 is one scheduling spike on the shared host; the repeats
put the tail where the median is. The round trip stays above a millisecond
because both directions cross DDS and the firmware answers between them, so
the p50 is the wakeup plus two stack crossings, not the wire. The tickless
rows keep the kick's median and tail: the timer never paces the transmit, so
there is nothing to regress against #703.

Ticket #719 starts from these rows and asks how much lower idle can go:
the floor under an empty node, a profile of one idle minute, the
callback-group events executor against the shipped spin, and USB-serial
latency. See [the idle spike](bridge-spike-719.md).

## Events executor

Ticket #765 adopts `rclcpp::executors::EventsCBGExecutor` with one thread
after fixing the stall the spike measured. `make bench-executor` loads the
shipped component in a standalone main and spins it with `rclcpp::spin`
(`single`, the pre-#765 baseline) and with the events executor
(`events`). Twenty-second CPU windows, fifty publish-to-echo samples at
2 Hz, Jazzy dev image, Fast DDS:

| executor | idle | 10 Hz | p50 | p99 |
| --- | --- | --- | --- | --- |
| single | 0.25% | 1.00% | 2.59 ms | 5.79 ms |
| events, 1 thread | 0.30% | 0.95% | 2.58 ms | 4.82 ms |

The stall was the receive wakeup, not the transmit kick: the link
waitable's helper raises its first edge before a spinning executor syncs
its groups, and the events executor only runs what the readiness callback
reports, which is null for that edge. The unexecuted edge latches the
waitable's pending flag and parks the helper, so echoes wait for the next
timer tick. The kick has no latch and always ran; traces show the
subscription, the kick and the transmit inside one millisecond while the
echo waits. The p50 sat at exactly one heartbeat because the probe
publishes at 2 Hz, the heartbeat's own rate, so every sample waits out
one tick. Registering replays a latched edge
(`LinkWaitable::set_on_ready_callback`), which heals it; wait-set
executors never needed it.

The merged executor does not cap its event queue in this tree's rclcpp
(28.1.22): the shipped event queue documents unbounded growth, and the
callback-group scheduler exposes no bound. The bridge stays out of that
state by construction: every subscription is keep-last at a finite depth,
so the middleware sheds overload arrivals before they become executor
events (a two-thousand-message burst drains in under a tenth of a second
under both executors); the timer is one-shot, the waitables latch a
single edge, and the servers wait behind the waker. Past serial capacity
the scheduler sheds and counts, as under `rclcpp::spin`.
