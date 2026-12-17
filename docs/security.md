# Device and graph trust model

A serial cable is a trust boundary. Anyone holding the plug can send any
byte, swap the board behind the port, or brown-out the MCU into a reset
loop. This page states what the bridge enforces against that device, what
it does not promise, and where the remaining enforcement lives.

## Threat model

The bridge treats everything arriving on the serial line as untrusted
input: malformed frames, hostile handshake announces, floods of topics,
services, parameters, log lines and resets, and a different board
appearing behind the same port after a USB renumbering. The enforced
limits below restrict what such a device can make the bridge do: how many
endpoints it can create, how fast it can force re-handshakes, and which
graph names it can claim.

Two things users expect are not protections. A launch namespace never
confines a board: it only places relative names, so one sketch serves
many robots without reflashing. And nothing here authenticates the
device: USB serial numbers can be spoofed, and `expected_node_name`
checks the name the device announces, which an attacker holding the
cable can set to anything. Physical access to the serial line is full
control of the device side.

## Enforced limits

Every limit below is on by default. Tunables are read-only bridge
parameters, fixed before the link opens.

| Protection | Parameter | Default |
| --- | --- | --- |
| One opener per port: a second bridge, monitor or agent gets a busy error, never a shared handle | `port` names the device; prefer a `/dev/serial/by-id/` path | `/dev/ttyACM0` |
| Every frame carries CRC-16/MCRF4XX; a bad frame is dropped and counted, never dispatched | Fixed; no parameter | Always on |
| At most this many announced parameters, services and actions collected in one handshake; past the cap the walk is abandoned | `max_params`, `max_services`, `max_actions` | `255` each |
| At most this many MCU parameter declares kept over the bridge's life; past the cap a name is refused with a warning | `max_mcu_params` | `255` |
| Resets per rolling minute before the re-handshake holds with exponential backoff, shown in `/diagnostics` as `reset hold` | `max_resets_per_minute` | `10` |
| Most ROS endpoint creations per minute; while the budget is spent a route waits instead of creating | Fixed; no parameter | `60` per minute |
| The MCU node name this bridge serves; a HELLO with another name is refused with an error, and a changed name between handshakes rebuilds every endpoint without pushing old parameter values | `expected_node_name`, empty allows any | Empty |
| Announced names resolve under the bridge namespace; absolute names are refused, graph-critical names are denied, and the optional allow list restricts by direction, name and type | `names.allow`, empty allows anything but the denied names | Empty |
| Device-supplied text is sanitised before it reaches a log or `/diagnostics`; MCU log lines are capped per steady second with a suppression summary | `mcu_log.max_lines_per_sec`, `0` sets no limit | `20` |
| Host-to-MCU traffic is paced per topic and capped to a fraction of the link; type verdicts are cached for the bridge's life | `rate_limit.default_hz`, `rate_limit.overrides`, `tx_budget_pct` | `0.0` (none), empty, `50` |

Every policy refusal above names its reason in the bridge log and
appears in `/diagnostics`, so a misconfigured firmware shows up as a
verdict, not as silence. Corrupt frames are dropped and counted
without a per-frame log line. The denylist covers `rosout`, `diagnostics`,
`parameter_events`, and the node's parameter and logging service names;
the bridge's own `/diagnostics` topic is created at startup and never
depends on a name the device announces.

## What the bridge does not do

The bridge does not authenticate the device and does not control who on
the ROS graph may use what the device announces. A namespace places
endpoints; it confines nothing. If a compromised or swapped board must
not reach an actuator, a parameter, or a privileged service, enforce
that on the graph side with SROS2, below.

## SROS2 guidance

Treat the bridge node as the device's representative on the graph and
write the policy around it:

- Put each bridge instance in its own SROS2 enclave, backed by a
  keystore, so the policy names the bridge node and nothing else.
- Grant exactly the endpoints the firmware announces: its topics,
  services and actions under the bridge namespace, plus the bridge's
  own `/diagnostics`. List the final graph names with `ros2 node info`
  and `ros2 topic info` after connecting, since remappings rename
  endpoints on the graph while the bridge's own lists keep the
  announced names.
- Keep `names.allow` tight so the endpoint set stays predictable, and
  let SROS2 do the enforcing: the allow list is hygiene, the enclave
  policy is the boundary.
- MCU parameters live on the bridge node itself, not on a separate
  node named after the MCU. A policy that must block parameter writes
  restricts the bridge node's parameter services (`set_parameters`
  and friends); readers of MCU state go through the same node.
- MCU services and actions follow the same rule as topics: each
  direction is a graph endpoint of the bridge node, so the policy
  grants the called service or action by its final graph name.

Follow the SROS2 tutorial of your ROS 2 distribution to create the
keystore, write the policy files, and start the bridge with security
enabled. Without SROS2, any graph participant can call, publish to, or
subscribe to whatever the bridge exposes.

## Reporting

A suspected bypass of any limit above, or of the framing and handshake
checks behind them, is a vulnerability: report it privately following
[SECURITY.md](../SECURITY.md), not through the public issue tracker.
