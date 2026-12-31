# ros2serial design

Oct 20, 2026 · @Alexis Pojomovsky · from the kickoff proposal v3, which superseded v2 (Oct 3, 2026); both are in the git history

> **How to use this document.** Part I is the design: what we build and why. Part II is the implementation specification: repository layout, exact protocol details, APIs, test strategy, CI, research tickets and the seed backlog. An agent creating tickets should start from Part II, section "Epics and seed tickets", and follow the links back into Part I for rationale. Where something is still unknown, Part II names a research ticket and a default to use until it is answered, so no ticket is blocked on a decision. Everything is built test-first, and every test runs on GitHub Actions.
>
> **New here?** Start with the [architecture page](02-architecture.md): five diagrams from the sketch to the ROS 2 graph. To change X, read Y: firmware behavior, Part I from Architecture through User API; wire bytes, Part II Protocol details plus `spec/protocol.md`; code layout and test scopes, the architecture Containers section plus Part II Repository layout; generator output, Part II Code generator specification; bridge internals, Part II Bridge specification.

# Part I: Design

## Vision and non-goals

The goal is to offer in ROS 2 what rosserial offered in ROS 1: publishing and subscribing to topics from a small microcontroller, down to 8-bit AVR and PIC, in a few steps and without having to learn DDS or micro-ROS.

The intended user experience is a hobbyist's: install a library, declare a few topics, publish, call spin. The intended engineering standard is a professional's: someone shipping a product on an 8-bit or small 32-bit MCU should be able to choose this library and defend that choice in a design review.

**Goals**

- A user experience equivalent to rosserial, with naming adapted to ROS 2 conventions, and a migration guide that ports an existing rosserial sketch to the one C++ API.
- MCU core in C99, with no malloc, no external dependencies and no hardware access, portable across architectures (AVR, PIC, ARM Cortex-M, RISC-V), endianness and compilers (avr-gcc, epic-cc, arm-none-eabi-gcc, XC8 and other C99 compilers).
- Small-part constraint: the core must eventually fit PIC16-class parts (PIC16F1938 class: 1 KB RAM, linear addressing) as well as Uno/Mega-class boards (2 KB tight bound on the Uno). PIC work comes last, but the constraint shapes the core now.
- On the host side, a regular ROS 2 node (Jazzy onwards) that works with any RMW (Fast DDS, Cyclone, rmw_zenoh).
- Transparency: the user writes or reuses `.msg` files and the MCU code is generated, or uses the bundled common types directly.
- A written, versioned protocol specification with test vectors, so third parties can implement it.

**Non-goals**

- Interoperability with MAVLink or other ecosystems.
- Competing with micro-ROS on 32-bit MCUs with an RTOS.
- Full QoS and taking part in DDS discovery from the MCU.
- Transports other than serial (UART, USB CDC).
- ROS 1 or ROS 2 distros older than Jazzy.
- Windows hosts in v1 (Linux first, macOS best effort).

ros2serial stays serial-only: the design targets serial-attached, memory-constrained boards, and a network link needs authentication that the protocol does not have. For WiFi-capable boards, see [zenoh-pico](https://github.com/eclipse-zenoh/zenoh-pico) or [micro-ROS](https://micro.ros.org).

## Hardware tiers

*Status (0.3.0): built: tier M on Uno and Mega in simavr, the CH32V003, STM32F103 and RP2040 ports with budgets; planned: PIC in Phase 5.*

Tiers are defined by resources, not ISA bitness: a 32-bit core is not automatically big.

| Tier | Examples | RAM | Features |
| --- | --- | --- | --- |
| S | PIC16F1938 class (PIC14E, Phase 5); PIC16F877A as a Float32-only stretch goal | 368 B to 1 KB | Publish and subscribe, compact handshake, optional log |
| M | Arduino Uno (ATmega328P) + Mega (ATmega2560), the validation platforms; CH32V00x (Phase 3); PIC18F2455/4550 (Phase 5) | 2 KB on Uno and PIC18F4550, 8 KB on Mega | Everything in P0 and P1 |
| L | STM32 (one small + one mid, Phase 3), RP2040, ESP32, S3 and C3 built in CI via the Arduino layout | 32 KB or more | Everything; full-width `float64` by default |

Features are selected at compile time (`R2S_WITH_TIME`, `R2S_WITH_LOG`, `R2S_WITH_PARAMS`, `R2S_WITH_SERVICES`, `R2S_WITH_ACTIONS`, `R2S_WITH_CODEC`, `R2S_WITH_RX_RING`), so a tier S build carries only publish and subscribe.

Proposed targets, to adjust with the Phase 0 spike and Phase 1 measurements:

| Tier | Core with 1 publisher + 1 subscriber (Float32, Twist) |
| --- | --- |
| S | < 200 B RAM including buffers, < 4K words flash |
| M | < 400 B RAM including buffers, < 4 KB flash (P0 features), measured as the delta over an empty sketch that uses the same serial driver. A throwaway K1 build measured +137 B and +2.6 KB on a Uno build, against +706 B and +9.0 KB for the smallest rosserial configuration |

## Scope: parity with rosserial

*Status (0.2.0): built: P0 publish/subscribe, handshake, log, time estimation, runtime and static C++, the reliable channel, and the rosserial migration guide, parameters in #155, and services in #156; specified: services and actions in #316. Status (0.4.0): built: the generator action support in X10a (#317), the MCU action server in X10b (#318), and the bridge action server in X10c (#319) with end-to-end scenarios in X10d (#320).*

| Feature | Priority | Notes |
| --- | --- | --- |
| Publish and subscribe | P0 | Float32 and Twist first, then Range, Imu and JointState |
| Handshake and topic announcement | P0 | Full mode; compact mode for tier S (Phase 5) |
| Sync loss detection, reconnection, MCU reset detection | P0 | rCOBS resync, heartbeat, host-assigned session token |
| Logging to the host (`/rosout`) | P0 | Non-variadic, per-type API; flash strings |
| Time synchronization (`now()` on the MCU) | P0 | Host-side estimation; see Time |
| C++ API, runtime registration with ROS 2 names | P0 | Objects declared at file scope; gcc-class targets; see User API |
| C++ API, static topics | P0 | Topics from the X-macro list; `r2s.yaml` emits a C API only; see User API |
| C++ API, one runtime registration path | P0 (Phase 2) | gcc-class targets; see User API |
| Parameters | P1 | Declared by the MCU, exposed as ROS 2 parameters of the bridge node |
| Services (server and client) | P1 | Need the reliable channel |
| TF and diagnostics | P2 | Probably better handled on the host |
| Actions | P1 | Minimal action server on the MCU (one active goal per action), bridge as the ROS 2 action server; needs services and the reliable channel |

The list is still based on prior knowledge of rosserial; the Phase 0 archaeology validated it against the source code.

## Architecture

*Status (0.1.0): built: one bridge per serial port; framing gives each link its own framer instance, so several links share one process (#122).*

```
 build time                                        runtime
 ----------                                        -------
 .msg files ──► r2s-gen (.msg parser) ──►  MCU firmware                          host
 r2s.yaml or               │                 ┌──────────────────────┐   serial   ┌─────────────────────┐
 X-macro list              ▼                 │ user code            │  (rCOBS    │ r2s bridge (rclcpp) │
                 C99 headers and sources:    │  └ C++ layer (opt.)  │ ◄─frames─► │  ├ session          │
                 types, field descriptors,   │  └ topic table,      │            │  ├ packed ⇄ CDR      │
                 topic table, typed publish  │     descriptors      │            │  │  (introspection)  │
                 functions, dispatch;        │  └ r2s core (C99)    │            │  └ generic pub/sub  │──► any RMW
                 bundled Arduino library     │     codec interpreter│            └─────────────────────┘
                                             │  └ port glue         │
                                             └──────────────────────┘
```

The host has the message packages installed, as for any ROS 2 node. The MCU only carries the descriptors for the types and topics it declares.

## Two zones: portable core and comfortable layer

The PIC16 constraints are real but should only cost something where PIC actually compiles. The code is split into two zones, and CI enforces the boundary.

| | Portable core | Comfortable layer |
| --- | --- | --- |
| What | Framing, CRC, session, time, log, codec interpreter, C API, static topic table | C++ API, runtime registration with ROS 2 names |
| Language | C99 | The epic-cc C++ subset (see User API) |
| Rules | No function pointers, no recursion, no malloc, no VLAs, no 64-bit arithmetic, no float arithmetic, bounded loops and nesting, buffers that fit one RAM bank on PIC | Templates, namespaces, classes; stored callbacks allowed on gcc-class targets only; no exceptions, RTTI, heap, multiple inheritance or virtuals |
| Compiled by | Every target | AVR, 32-bit gcc targets; static C++ path also on epic-cc |

Why these core rules: on small 8-bit parts an indirect call is lowered to a compare-and-call chain (epic-cc does this on every PIC core, about 10 words per call site per candidate), the hardware call stack is a few levels deep, recursion is a compile error, and floating point is a large software library. None of the rules costs anything measurable on AVR or 32-bit parts.

PIC-enabling rules that apply from day one, even though PIC work comes last:

- no function pointers in the core;
- static topic dispatch through a generated `switch`;
- flash-string and RAM-string entry points kept separate;
- no float arithmetic in the core (floats are copied as bytes);
- every buffer small enough to fit one bank where the target banks RAM.

## Declaring topics

*Status (0.2.0): built: runtime registration, the X-macro list, and `r2s.yaml` with the generator, plus the rosserial migration guide in Phase 2.*

This section is the contributor view: it says what each route costs inside the
implementation. The reader-facing guide to the same choice is [Choosing how to
declare your topics](declaring-topics.md), with [Building in C or without the
Arduino library](c-and-bare-metal.md) for the C and generator sides.

There are four ways to declare topics, and they fall into two groups: the three
that run on the Arduino library (runtime objects, an X-macro list, and a type
library that feeds either), and `r2s.yaml` with the generator. All of them
produce the same wire behavior and run the same conformance and end-to-end
tests.

**1. Runtime registration, ROS 2 names** (every gcc-class target, which covers every Arduino board). The sketch declares its topics as objects, and the firmware registers them while it runs:

```cpp
#include <ros2serial.h>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/twist.hpp>

void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { (void)msg; }

r2s::Node node("base_controller");
r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);
```

The topics live in a RAM table the runtime layer fills, and registration closes at the first spin: a later registration is an error the node reports, never a silent re-handshake. The core calls one C hook for the dispatch, which the C++ layer implements with a stored callback, so the core itself keeps no function pointer (see User API).

**2. An X-macro list in the sketch** (Arduino, no Python involved). The Arduino library ships descriptors for a bundle of common types (`std_msgs`, `geometry_msgs`, `sensor_msgs`), each variable-length field bounded by a chosen capacity in `BUNDLE_BOUNDS`:

```cpp
#define R2S_NODE_NAME "base_controller"
#define R2S_TOPICS(X) \
  X(Publisher, std_msgs::msg::Float32, battery_pub, "battery") \
  X(Subscription, geometry_msgs::msg::Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel)
#include <ros2serial.h>
```

A C sketch spells the same rows with the generated C struct name instead of the double-colon type:

```c
#define R2S_NODE_NAME "base_controller"
#define R2S_TOPICS(X) \
  X(Publisher, std_msgs__msg__Float32, battery_pub, "battery") \
  X(Subscription, geometry_msgs__msg__Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel)
#include <ros2serial.h>
```

The header expands either spelling into the topic table, the typed publish functions and the dispatch `switch` inside the sketch's translation unit. The library's own sources (core and bundled descriptors) compile separately and never need the list; the linker drops unused descriptors. Changing the bound of a bundled type means switching to the generator, or emitting a library for that type with the bound you choose (route 4). The header counts the rows itself, so an empty list fails the build with the generator's message instead of emitting an empty table.

A service has no row form: it is a runtime object (`r2s::Service`, `r2s::Client`) or a generated table. An action has both, `r2s::action::Server` and a row under `R2S_ACTIONS(X)`. The reader-facing page for this route, including what a type library cannot carry, is [the library route and its config boundary](type-library.md).

**3. `r2s.yaml` and the generator** (custom messages, bare metal, CMake, PlatformIO, PIC):

```yaml
# r2s.yaml
node: base_controller
distro: jazzy
handshake: full            # compact is specified, and the generator refuses it for now
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
  - name: cmd_vel
    type: geometry_msgs/msg/Twist
    direction: sub
    qos: keep_latest
bounds:
  std_msgs/msg/Header.frame_id: 24
  sensor_msgs/msg/JointState.name: [4, 12]   # up to 4 names, 12 chars each
  sensor_msgs/msg/JointState.position: 4
```

Whatever the source, the core reads topics through three accessors (`r2s_topic_count()`, `r2s_topic_get()`, `r2s_topic_copy()`), backed either by a constant table in flash (ways 2 and 3) or by the RAM table (way 1). The firmware binds one or the other at configure time, through `r2s_session_configure()` or `r2s_session_configure_ram()`: flash and RAM addresses overlap on AVR, so the readers cannot tell a flash table from a RAM table and the caller names its home. The copy reads each flash entry byte through `R2S_FLASH_READ_BYTE`, where a direct dereference would fetch the wrong bytes; the table's name strings stay in RAM. No function pointers are involved in the core.

From the topic list the static paths emit:

- message structs and their field descriptors, for the types used only;
- the topic table (IDs, names, type names, hashes, flags) as constant data in flash;
- one typed publish function per published topic, for example `r2s_publish_battery(const std_msgs__msg__Float32 *)` in the generator's C naming (an X-macro row names its object and C++ type instead, for example `r2s_publish_battery_pub(const std_msgs::msg::Float32 *)`);
- receive dispatch as a `switch (topic_id)` that calls a user-implemented handler for each subscription, for example `r2s_on_cmd_vel(const geometry_msgs__msg__Twist *)` in the generator's C naming (an X-macro row names its own callback, for example `on_cmd_vel(const geometry_msgs::msg::Twist &)`);
- a shared receive buffer (a union of the subscribed types) and frame sizes computed from the largest message in each direction.

User topic IDs run from 16 in configuration order. The flags carry direction, narrow, keep-latest and reliable, with the narrow bit forced on builds whose C `double` is 32 bits. The frame limit covers the largest frame the configuration moves: topic payloads, the HELLO and TOPIC announces, and the service and action declares, calls, goals, results and feedbacks with their fixed per-opcode header bytes (`gen/r2s_gen/wire.py`), and a smaller `limits.max_frame` override is a generator error. A topic name maps onto C by replacing `/` with `_`, and two names with the same mapping are a generator error.

Topic names still live in the firmware, and the launch file can still remap them (see User API).

**4. A type library for the user's own types** (same routes, no `r2s.yaml`). `r2s-gen types` emits the same shape of library as route 2 from an explicit type list, so a custom type reaches the X-macro list and the runtime objects unchanged. The list is a command line or a file, and every variable-length field takes its bound from the `.msg` or from the list:

```
r2s-gen types robot_interfaces/msg/Battery --msg-path src --out firmware/lib   --bound robot_interfaces/msg/Battery.cells=8
```

A service or an action is named as itself and expands to the parts its definition splits into, and the bound names the part: `--bound robot_interfaces/action/Run_Result.note=24`. `--write-config` writes the equivalent file, so a one-off command becomes a reviewable one. The library's name carries the digest of its type list and bounds, so two libraries never share a name and Arduino cannot pick one over the other. The sketch header includes every header the library ships, so a topic row names its message type with no include of its own. Each carried type ships a payload constant, and the sketch header checks every row against the build's `R2S_MAX_FRAME`, failing the build with the offending object's name, with one more check per carried service against `SVC_MAX_CALL_PAYLOAD`; the runtime route gets the same check as a `constexpr` over the library. `r2s.yaml` stays the input where a firmware needs what a type list cannot say: `limits.max_frame`, `features`, `tier` and the service and action indices the static C hook API switches on.

## Wire encoding: packed, converted on the host

**What the choice is.** The wire encoding is the byte layout of a message on the serial line. DDS uses CDR. CDR aligns every field to its own size, inserting padding bytes, and prepends a 4-byte header. A packed layout writes fields one after the other with no padding. With CDR the bridge could forward bytes unchanged. With packed, the bridge converts.

**Decision: packed little-endian, converted to CDR by the bridge.**

- Lighter on the wire and in RAM: no padding, no encapsulation header.
- More portable: the codec writes each field byte by byte in a fixed order, so it works the same on little- and big-endian MCUs, with or without alignment restrictions, and never `memcpy`s a whole struct.
- The conversion costs almost nothing on the host. The bridge walks the message with `rosidl_typesupport_introspection`, fills a message in memory and serializes it with `rmw_serialize` before publishing through a generic publisher. The bridge needs introspection anyway to handle types it was not compiled against.

The CDR comparison stays in [the encoding benchmark](benchmarks/encoding-packed-vs-cdr-vs-mavlink.md) (Phase 2) as a check on this decision, not as the deciding input.

**Encoding rules (draft for the spec)**

| `.msg` type | Wire |
| --- | --- |
| `bool`, `byte`, `char`, `int8`, `uint8` | 1 byte |
| `int16` to `int64`, `uint16` to `uint64` | Fixed width, little-endian |
| `float32` | IEEE 754 binary32, little-endian |
| `float64` | IEEE 754 binary64; binary32 when the topic is narrow |
| `string`, `string<=N` | Varint length + bytes, no terminator |
| `T[N]` (fixed array) | N elements, no prefix |
| `T[]`, `T[<=N]` | Varint length + elements |
| Nested message | Fields inline, in declaration order |

`wstring` and `wchar` have no encoding: the generator rejects a message that uses them, naming the field.

Lengths are varints (LEB128): 1 byte for values under 128, which covers almost all bounded fields. As a result **the layout does not depend on the bounds**. The host never needs to know the bound chosen for a field. It only needs to know whether the topic is narrow.

**`float64` and narrow topics.** On a toolchain whose `double` is 32 bits (avr-gcc by default, epic-cc, XC8 in common configurations), sending binary64 carries no extra precision, so every topic is narrow on such a build: all `float64` fields travel as binary32 and the bridge widens them. The build detects this from `<float.h>` (`DBL_MANT_DIG == FLT_MANT_DIG`) and forces the narrow flag in the topic table; no binary64 conversion code exists on these targets. On toolchains with a 64-bit `double` (tier L), the wire carries binary64 by default and a topic can opt into narrow (`narrow_float64: true`) to save bandwidth.

**Floats are bytes in the core.** The core and the codec copy float bytes and never do float arithmetic, so no software float library is pulled in. The only exception is the narrowing cast on tier L opt-in topics, where the hardware or library cost is irrelevant. IEEE binary32 is assumed for `float` (4 bytes, 24-bit mantissa); no build asserts it.

**64-bit integers as bytes, never as arithmetic.** The codec copies `int64` and `uint64` fields as 8 bytes, and the parameter layer moves their bit patterns through `uint64_t` only, so no 64-bit arithmetic reaches the code. 8-bit toolchains handle 64-bit arithmetic badly, and none of it is needed.

**Bound violations** are never silently truncated. When publishing, the serializer returns an error. On reception, the decoder drops the frame and reports the topic and the field to the host, which logs a warning naming both. The host has no bounds, so only the MCU checks them; both sides drop a payload that is truncated or has bytes left over.

**Strings carry no `0x00`.** The MCU holds strings NUL-terminated, so a string containing a `0x00` byte would be cut short without notice. Neither side sends one, and both drop a payload that has one; the bridge logs the topic and field instead of publishing a shortened string.

## Protocol draft (v4)

*Status (0.2.0): built: full-mode handshake, time, log, heartbeat, error and reliable channels; specified: parameters in #133, services and actions in #316; compact mode lands with tier S in Phase 5.*

```
frame = rCOBS( topic_id[1] | seq[1] | payload[N] | crc16[2] ) + 0x00
```

| Field | Size | Purpose |
| --- | --- | --- |
| topic_id | 1 byte | 0 to 15 reserved for the system; 16 to 255 for user topics |
| seq | 1 byte | Per-direction, per-topic counter to detect lost frames |
| payload | N bytes | Packed message |
| crc16 | 2 bytes, little-endian | CRC-16/MCRF4XX (polynomial 0x1021 reflected, init 0xFFFF, no final XOR) over topic_id, seq and payload, computed bitwise (no 512-byte table). Appended little-endian, the CRC over the whole frame is 0, so the receiver checks one value |
| rCOBS and delimiter | 2 bytes up to 253 bytes of frame | One code byte (plus one per extra 254 bytes) and the trailing 0x00 |

**Why reverse COBS.** COBS replaces every 0x00 so that 0x00 can mark the end of a frame, but each code byte comes *before* its block, so an encoder must look up to 254 bytes ahead: in practice, a full TX buffer. rCOBS puts each code byte *after* its block. The encoder needs only a counter, so the MCU serializes, computes the CRC and encodes in one pass, straight to the UART. The receiver buffers the frame anyway and decodes it backwards, in place. Overhead and resync behavior are the same as COBS. The exact encoding is in Part II.

**Reserved IDs (draft):** 0 handshake and control, 1 time, 2 log, 3 parameters, 4 heartbeat, 5 error report, 6 reliable-channel ack, 7 services, 8 actions, 9 to 15 reserved.

**Handshake.** Either side can start it. The MCU sends `HELLO` on boot, and the host sends `HELLO_REQ` when it connects or detects a problem. The MCU's reply contains a header and one entry per topic.

- Header: protocol version, handshake mode, maximum frame size, RX capacity, tick rate, feature bits, topic, parameter, service and action counts, node name, and a session token the host assigns (0 before the first READY).
- Topic entry, full mode: ID, direction (pub or sub), type name (for example `geometry_msgs/msg/Twist`), the first 8 bytes of the REP-2011 RIHS01 type hash, profile flags (narrow), topic name, and a QoS hint (best effort or reliable, keep-latest).
- Topic entry, compact mode (tier S): ID, direction, type hash, a hash of the topic name, and flags. Neither the generator's node map nor the bridge's loader exists yet, so compact mode is specified but refused on both sides. The names still come from the firmware's config; they just do not occupy its flash once it lands.

The bridge loads the type support for each type name and compares the hash with the one from the installed package. If they differ, it refuses that topic with a clear error, without dropping the session.

**Session, reset and reconnection.** Heartbeats run in both directions. The host treats any of these as an MCU reset and redoes the handshake and the time sync: a `HELLO` carrying no token or a different token than the one recorded, an unsolicited `HELLO` while connected, or a `HELLO` sent in reply to a heartbeat. An MCU that is not connected answers any non-handshake host frame with a rate-limited `HELLO`, so a reset is detected within one heartbeat period, without entropy. If the MCU stops seeing host traffic, it stops publishing and returns to announcing.

**Losses and errors.** User topics are best effort. A gap in `seq` increments a counter that the bridge publishes as diagnostics. A serialized publish that fails on the ROS graph is dropped the same way: the bridge logs the topic and counts the failure per topic instead of aborting. Parameters, services, actions and the handshake use a small reliable channel (stop-and-wait with ack on ID 6, one outstanding message per direction); action feedback stays best effort.

**Flow control.** The MCU announces its RX capacity (the size of its frame buffer). The bridge rate-limits host-to-MCU traffic per topic, caps its total host-to-MCU bandwidth to a fraction of the link, and, for keep-latest topics such as `cmd_vel`, keeps only the most recent message instead of queueing. Topics are serviced round-robin, so one busy topic cannot starve the others. Pending control frames coalesce while the link is wedged ([SES-33]): one per control kind and one TOPIC_STATUS per topic id, dropped on re-handshake, with the replaced count in `/diagnostics`.

## Receiving and sending bytes

The core never registers an interrupt or touches a UART. It pulls received bytes from the port inside `r2s_spin_some()` and pushes encoded bytes to the port while publishing:

```c
#include <stdint.h>
void r2s_spin_some(void);   /* pull bytes, decode, dispatch, heartbeats, time */
void r2s_rx_push(uint8_t byte);   /* the only ISR-safe call; only with R2S_WITH_RX_RING */
```

**Receive.** `spin_some` reads bytes through `r2s_port_read()` (non-blocking) one at a time until a frame is complete or no data is left, then decodes and dispatches it, up to `R2S_SPIN_MAX_FRAMES` frames per call. A spin that spends its transmit budget (`R2S_SPIN_MAX_TX`, below) stops polling early and leaves the rest queued, so answering a flooding host never starves the application loop. Because the core decides how much to read, a complete frame is never overwritten by the next one: unread bytes simply stay in the port's buffer. Handlers run only from `spin_some`, never from inside a publish or an interrupt. The framer records the tick at which each frame's delimiter arrived; the time sync uses it.

Many HALs already keep their own interrupt-driven ring (Arduino's `HardwareSerial`, epic-hal's `lib/serial`). On those, `r2s_port_read` reads from it and the core keeps no second ring, which would waste RAM on a small part.

For ports without a ring, `R2S_WITH_RX_RING` enables a single-producer, single-consumer ring fed by `r2s_rx_push` from the UART interrupt; the core then provides `r2s_port_read` itself. `R2S_RX_RING_SIZE` sets the slots, a power of two from 2 to 256, and one slot stays empty so a full ring never looks like an empty one: the default 256 holds the wire form of a default-maximum frame. A byte that arrives on a full ring is dropped. It is safe on any target because:

- The ring is at most 256 bytes, so head and tail are `uint8_t`. A one-byte store is atomic on every MCU we target, so no locks or disabling interrupts are needed.
- Only the ISR writes `head` and only `spin_some` writes `tail`. Both are `volatile`.
- `R2S_MEMORY_BARRIER()` defaults to a compiler barrier on GCC and Clang and to empty elsewhere; a port whose core reorders memory accesses defines its own.

rCOBS decoding runs backwards in place in the frame buffer once the delimiter arrives (the decoded frame ends up right-aligned in the buffer), followed by one CRC pass. Neither step needs a second copy.

**Transmit.** A publish first computes the frame's encoded size bound and asks the port for free space with `r2s_port_tx_free()`. If the frame does not fit, the publish returns `R2S_ERR_TX_BUSY` and writes nothing, so the user's loop never blocks on a slow link and a frame is never half-sent. Otherwise the codec serializes field by field into the CRC and the rCOBS encoder, which hands small chunks (`R2S_TX_CHUNK`, default 8 bytes) to `r2s_port_write`. A port with a blocking write and no TX buffer reports `0xFFFF` free space and accepts blocking. The message must not change during the call, because the codec reads it once to measure and once to stream. If it grows, shrinks or breaks its bound in between, the publish returns `R2S_ERR_BOUNDS` and `r2s_tx_end()` closes the bytes already streamed with a delimiter and no CRC. The receiver drops them as a damaged frame, and the topic's sequence number holds, so the next publish carries it. One `r2s_spin_some()` call sends at most `R2S_SPIN_MAX_TX` frames (default 2) across its answers, retries, heartbeat and error reports; frames past the budget wait for later spins, and the host retry rules cover the wait. Two fit so one request that earns a pair, an ack with its reply, still goes out together.

The boot HELLO goes out behind one `0x00` (`r2s_tx_flush_line()`), because a chip whose ROM loader logs on the data UART hands the line to the firmware with bytes on it and no delimiter. Without the flush those bytes prefix the first HELLO, which the host drops for a bad CRC, and the handshake waits for the 1 s repeat. The flush is the boot's alone: every later HELLO starts a line the core owns.

| Port | RX path | TX path |
| --- | --- | --- |
| Arduino (any core) | `r2s_port_read` reads `Serial` | `Serial.write`, which blocks, so `0xFFFF` |
| AVR bare metal (planned) | `R2S_WITH_RX_RING` fed from `ISR(USART_RX_vect)` | Blocking write |
| PIC with epic-hal (Phase 5) | polled EUSART1 | Blocking write |
| STM32 | `R2S_WITH_RX_RING` fed from `USART1_IRQHandler` | Blocking write |
| RP2040 | DMA in circular mode plus an idle-line interrupt | DMA or ring |

## Time

*Status (0.2.0): built: PONG with delimiter tick, CORRECTION and `r2s_now()` with the host estimator; measured: the accuracy figure in the scenario 8 end-to-end test.*

**What rosserial did.** Right after connecting, and then every few seconds, the MCU asked the host for the current time. When the reply came, the MCU stored an offset from its own `millis()`, correcting for the round trip. From then on `nh.now()` was that offset plus `millis()`, with millisecond resolution: the clock the native `r2s_now()` now reads. That is how sketches stamped their messages.

**Why it matters for IMUs.** A 150-byte Imu frame takes about 13 ms to send at 115200 baud. USB-serial adapters add jitter on top: an FTDI adapter's default latency timer is 16 ms, and the Uno's ATmega16U2 and CH340 clones behave differently again. If the bridge stamped messages on arrival, the stamps would be late and irregular. Stamping at the moment of sampling needs `now()` on the MCU.

**Decision: keep rosserial's API, move the hard math to the host.**

1. The bridge periodically sends a ping on ID 1 and the MCU replies with the tick at which the ping's delimiter arrived. Replying is the MCU's only job here.
2. The bridge estimates offset and drift, keeping the samples with the smallest round trip (they have the least delay).
3. The bridge sends the MCU a correction: "tick T0 corresponds to ROS time S0, and the MCU clock is off by D ppm".
4. On the MCU, `r2s_now()` adds the elapsed ticks to S0 and applies `D` once per elapsed millisecond (one millisecond times one ppm is exactly one nanosecond). All arithmetic is 32-bit. The host sends a new correction at least every 5 s and the MCU reports time as unsynced if none arrives within 10 s, which bounds every intermediate value and handles tick wraparound.

The drift term matters: the Uno's ATmega328P runs from a ceramic resonator that can be off by thousands of ppm, which is several milliseconds per second.

The tick comes from the port: `millis()` on Arduino (a 32-bit millisecond counter that wraps at 2^32), a 1 ms tick from epic-hal on PIC, a hardware timer elsewhere. The tick rate is announced in the handshake. The bridge also sets the serial port to low latency where the OS supports it. Target accuracy: about 1 ms, bounded by the tick resolution. The receive path wakes on the port's readiness instead of sampling it on a timer, so a stamp is read when the byte arrives and no timer period sets the accuracy floor; the bridge's own idle cost is measured by `make bench-bridge`. The port seam stages one kernel read into many framer bytes, since the shared framer asks for one byte at a time, and each receive pass moves a bounded amount of work before re-arming, so a flooded link yields to heartbeats, diagnostics and parameters between passes. The transmit path wakes on ROS arrivals the same way, so a publish waits for no timer pass before the wire carries it; host-to-MCU latency is measured by `make bench-latency`. Timed work runs on a one-shot timer armed for the next real deadline, capped at one second, so an idle link sleeps instead of sampling on a period. Phase 2 measured the real figure in #348 (scenario 8); #655 restated it with the statistic named.

**What the measured figure means.** Scenario 8 judges the median error of the ten least delayed of about a hundred stamps in a ten second window, so the number describes the clock and not the probe that reads it. Host reads of a stamp are one-sided: a probe the scheduler starves reads the clock after the stamp arrived and reports it late, never early. An error computed against a minimum round trip is biased the same way, so the median over every stamp moved between 0.5 and 1.8 ms across twelve loaded runs on one host while the same link's clock error stayed in the hundreds of microseconds. Ranking by lag, rather than by error magnitude, is what keeps the judge honest: an error common to every stamp leaves the lag order alone, so a real clock error cannot hide by making some samples look lucky. On a quiet runner the ten least delayed stamps land within 359 µs across five runs. Adding a synthetic 2 ms error to every stamp of those same windows put all five over the 1 ms bound, so the judge still fails when the clock is genuinely wrong. Under CPU contention the window itself can still catch a transient: the corrections let the clock read 1 to 5 ms ahead for seconds and then pull it back (#774 measured 9 such windows in 44 loaded runs, with tight fastest-ten clusters, steady host clocks and normal minimum round trips, so neither probe scheduling, the round trip estimate, a clock step nor the one-shot timer re-arm of #773 explains them). The scenario therefore judges up to three windows and the run passes when a majority of the windows lands within the bound; a clock genuinely off by milliseconds fails every window. The lone nightly suite reruns a failed scenario once before the job may fail, so one bad run cannot turn the default branch red.

**Why the timer no longer bounds the accuracy.** The bridge used to read its link on a wall timer, so a PONG that came back in microseconds still waited for the next pass before the host timestamped it. That wait was one-sided, and the estimator's midpoint halves the round trip, so half of it reached every correction. The receive path now wakes on the port's readiness instead, so no timer pass stands between the byte and its stamp. The PING's own send time is still taken when the port accepts it rather than when the frame was queued, since the queue carries the same one-sided wait.

## User API

*Status (0.2.0): built: C, runtime C++ and static C++ APIs, and the rosserial migration guide.*

### C (P0)

One node per firmware, so the API needs no node handle. Names follow rosserial where possible and ROS 2 conventions where they differ (`spin_some`, `msg` in type names). Generated message types reuse the rosidl C naming (`geometry_msgs__msg__Twist`), so ROS 2 users recognize them. They are not ABI-compatible with `rosidl_generator_c`, but the two never get linked together.

```c
#include "r2s_generated.h"        /* from r2s-gen, or the X-macro list */

#include "r2s/r2s.h"

void set_motors(double x, double z);
float read_battery(void);

static std_msgs__msg__Float32 battery;

/* Declared by the generated header; called directly by r2s_spin_some(). */
void r2s_on_cmd_vel(const geometry_msgs__msg__Twist *msg)
{
    set_motors(msg->linear.x, msg->angular.z);
}

int main(void)
{
    r2s_init();
    for (;;) {
        battery.data = read_battery();
        (void)r2s_publish_battery(&battery);   /* R2S_ERR_TX_BUSY if the link is full */
        r2s_spin_some();
    }
}
```

Logging is non-variadic, one function per value type, and takes flash strings: `R2S_LOG_INFO("battery low")`, `R2S_LOG_INFO_U16("adc=", v)`. The macros wrap the literal so it stays in flash on AVR (`PSTR`) and pass it unchanged elsewhere. Some 8-bit toolchains cannot read varargs, and a format string costs flash on every target. This matches epic-hal's `epic_serial_put_*` API.

### C++ (P0)

**Compatibility bar: the epic-cc C++ subset.** Classes, constructors and destructors (including for globals), templates, namespaces and operator overloading are allowed. Exceptions, RTTI, the heap, multiple inheritance, virtual functions, the standard library and placement `new` are not. C++11 is the language level (Arduino's default is `gnu++11`). This builds with avr-g++, arm-none-eabi-g++, RISC-V g++, the ESP32 toolchain and epic-cc.

**1. Runtime registration, ROS 2 names** (every gcc-class target, which covers every Arduino board). The sketch declares its topics as objects, at file scope, and the firmware registers them while it runs:

```cpp
#include <ros2serial.h>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/twist.hpp>

/* The board hooks the sketch calls; a real firmware drives the hardware. */
static void set_motors(double linear, double angular) { (void)linear; (void)angular; }
static float read_battery(void) { return 0.0f; }

/* The port the node serves; on a board this is Serial. */
class StubStream
{
  public:
    void begin(unsigned long baud) { (void)baud; }
};
StubStream Serial;

r2s::Node node("base_controller");
r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { set_motors(msg.linear.x, msg.angular.z); }
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);

std_msgs::msg::Float32 battery;

void setup() { node.begin(Serial, 115200); }
void loop()  { battery.data = read_battery(); battery_pub.publish(battery); node.spin_some(); }
```

**2. Static topics** (every C++ target the compiler supports; on PIC it is a canary build, not validated hardware). The topic list comes from the X-macro list, and the dispatch `switch` is generated, so every handler call is direct:

```cpp
#define R2S_TOPICS(X) \
  X(Publisher, std_msgs::msg::Float32, battery_pub, "battery") \
  X(Subscription, geometry_msgs::msg::Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel)
#include <ros2serial.h>

/* The board hooks the sketch calls; a real firmware drives the hardware. */
static void set_motors(double linear, double angular) { (void)linear; (void)angular; }
static float read_battery(void) { return 0.0f; }

/* The port the node serves; on a board this is Serial. */
class StubStream
{
  public:
    void begin(unsigned long baud) { (void)baud; }
};
StubStream Serial;

r2s::Node node("base_controller");

std_msgs::msg::Float32 battery;

void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { set_motors(msg.linear.x, msg.angular.z); }

void setup() { node.begin(Serial, 115200); }
void loop()  { battery.data = read_battery(); battery_pub.publish(battery); node.spin_some(); }
```

**The 1-to-1 map.** The runtime API and the static API map line for line. Each runtime declaration has a twin X-macro line with the same words, type, object name, topic string and callback; everything after the declarations is identical. A runtime declaration with a QoS argument has no X-macro twin: the static path always announces best effort. The block below shows both forms side by side, so it is an illustration and not a program:

```text
// runtime
r2s::Node node("base_controller");
r2s::Publisher<std_msgs::msg::Float32>       battery_pub(node, "battery");
r2s::Subscription<geometry_msgs::msg::Twist> cmd_vel_sub(node, "cmd_vel", on_cmd_vel);

// static
#define R2S_TOPICS(X) \
  X(Publisher,    std_msgs::msg::Float32,    battery_pub, "battery") \
  X(Subscription, geometry_msgs::msg::Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel)
#include <ros2serial.h>
r2s::Node node("base_controller");

// identical in both
std_msgs::msg::Float32 battery;
void on_cmd_vel(const geometry_msgs::msg::Twist &msg) { set_motors(msg.linear.x, msg.angular.z); }
void setup() { node.begin(Serial, 115200); }
void loop()  { battery.data = read_battery(); battery_pub.publish(battery); node.spin_some(); }
```

**Naming rules.** The namespace is `r2s`; the classes are CamelCase (`Node`, `Publisher`, `Subscription`); the methods are snake_case as in rclcpp (`begin`, `publish`, `spin_some`, `connected`, `now`); the enumerators are SCREAMING_SNAKE_CASE as in rclcpp_action (`QoS::RELIABLE`, `GoalResponse::ACCEPT_AND_EXECUTE`); the messages are `pkg::msg::Type` from `<pkg/msg/type.hpp>`; the objects and the callbacks are named by the user, never by convention. The static classes live in the `static_api` inline namespace and the runtime classes in `runtime_api`, so the two `Node` spellings share `r2s::Node` while their mangled names stay distinct when one binary links both.

**What the runtime path costs in RAM.** Every topic the sketch registers takes one entry in the RAM topic table the core announces, so the marginal cost of a topic is the size of that entry: 14 bytes on an ATmega328P, where the entry holds the topic id, the flags, the first eight bytes of the type hash and the two name pointers. Beside the table, the runtime keeps one record per publisher and one per subscriber, 5 bytes each, and each subscriber also holds its own copy of the message, which lives in the sketch's `Subscription` object rather than in a runtime symbol. The table itself is sized for the worst case the build allows, so the total grows with the topic limit while the marginal cost per topic does not.

**What the runtime path announces.** A runtime topic carries direction, narrow and the QoS bits the sketch selects: the third constructor argument (`r2s::QoS::KEEP_LATEST`, `r2s::QoS::RELIABLE`), defaulting to best effort, which is the same announce a static topic without a `qos` line makes. The bridge honors the bits the same way for both paths.

The figures come from the linked firmware, not from a note: `scripts/build-examples.sh` prints the topic table's size, the per-topic cost, the publisher and subscriber records and the sketch's own objects for every board it builds, and `make test EXAMPLES=1` runs it.

The core calls one C hook for the dispatch, which the C++ layer implements with a stored callback, so the core itself stays free of function pointers. Each subscriber holds its own message storage, as in rosserial. The log macros take a literal, which stays in flash on AVR, and the RAM-text calls take a pointer. The runtime API stores its callbacks in the C++ layer, so no switch selects it and the core still holds no function pointer.

**Evidence for the split** (probe on Oct 20, 2026, epic-cc master `0a8828e` with a clang 18 front end, compile only, not simulated): a two-subscriber dispatch compiled to the same flash size in plain C and in C++ with template-instantiated direct calls (599 words on PIC18F4550, 594 on PIC16F1938). The same dispatch with stored callbacks cost 72 more words on PIC18F4550 and 159 more on PIC16F1938, growing with every subscriber. Non-virtual C++, including global constructors, already compiled for the PIC16F1938.

The C++ objects are globals, as in rosserial sketches, which relies on static constructors running before `setup()`. A conformance test checks construction order across source files on every supported compiler.

Destroying a declaration clears its record: the dispatch slot for a subscription, the registry entry for a publisher, service or action server. A frame, request or goal that arrives after is refused instead of reaching the dead object. Destroying after the first spin also sets the registration error, since the announced table outlives the object. The declarations are neither copyable nor movable, so sharing one between owners is refused at compile time. Every declaration takes the node first and exposes `ok()`: a post-bind or foreign-owner registration refuses, as does a full table or a name the frame cannot carry. One shared helper owns the bound, the claim and the refusal, so every channel admits through the same rules.

The node carries one registration flag across every channel: a refused topic, service or action each sets the same `registration_error()`, including a static bind the session would not take. A local refusal and a host rejection carry distinct codes: `R2S_ERR_NOT_REGISTERED` means the sketch never registered what the call names, while `R2S_ERR_TOPIC_REJECTED` means the host refused an announced topic. Sends that must not be silently lost are nodiscard: `publish`, `call`, `succeed`, `abort`, `canceled` and `publish_feedback` fail the `-Werror` build when their result is unchecked.

The message types carry their ROS 2 names only (`std_msgs::msg::Float32`); the rosserial spellings went with the compatibility layer, and the [migration guide](03-port-rosserial-sketch.md) ports sketches onto them.

### Services and actions (P1)

The service and action APIs mirror `rclcpp` and `rclcpp_action`: the MCU runs a minimal action server and the bridge is the ROS 2 action server on its behalf. The wire is `spec/protocol.md` sections 7.8 and 7.9; the board side is:

```cpp
#define R2S_WITH_SERVICES 1

#include <r2s/service.hpp>
#include <std_srvs/srv/trigger.hpp>

r2s::Node node("service_demo");

static void on_reset(const std_srvs::srv::Trigger::Request &,
                     std_srvs::srv::Trigger::Response & res)
{
    res.success = 1u;
}

r2s::Service<std_srvs::srv::Trigger> reset_srv(node, "reset", on_reset);
r2s::Client<std_srvs::srv::Trigger> trigger_cli(node, "trigger");
```

The action server is live: the generated action header carries the action
struct, with the goal, result and feedback message types as nested types, and
the `r2s::action::traits` specialization with the action's type name and the
first eight bytes of its hash. A sketch therefore names the action and no
part, and hand-writes neither the struct nor the trait. The server registers
when it is constructed, so the sketch keeps it alive while the node spins.

```cpp
#define R2S_WITH_ACTIONS
#include <r2s/action.hpp>
#include <r2s/runtime.hpp>
#include <tf2_msgs/action/lookup_transform.hpp>

r2s::Node node("action_demo");

static r2s::action::GoalResponse on_spin_goal(
    const tf2_msgs::action::LookupTransform::Goal & goal)
{
    (void)goal;
    return r2s::action::GoalResponse::ACCEPT_AND_EXECUTE;
}

static r2s::action::CancelResponse on_spin_cancel(
    const tf2_msgs::action::LookupTransform::Goal & goal)
{
    (void)goal;
    return r2s::action::CancelResponse::ACCEPT;
}

static void on_spin_accepted(
    r2s::action::ServerGoalHandle<tf2_msgs::action::LookupTransform> & handle)
{
    (void)handle;
}

r2s::action::Server<tf2_msgs::action::LookupTransform> spin(node, "spin", on_spin_goal,
                                                            on_spin_cancel,
                                                            on_spin_accepted);
```

Services arrive as `r2s::Service<T>` and `r2s::Client<T>` mirroring `rclcpp::Service` and `rclcpp::Client`, with headers at the rclcpp include paths (`<pkg/srv/name.hpp>`). Actions arrive as `r2s::action::Server<T>` mirroring `rclcpp_action::Server`, with `handle_goal`, `handle_cancel` and `handle_accepted` callbacks returning `GoalResponse` and `CancelResponse`, and a `ServerGoalHandle<T>` with `publish_feedback`, `succeed`, `abort`, `canceled` and `is_canceling`, with headers at `<pkg/action/name.hpp>`. A link loss or a reset drops every goal to IDLE, so the handle also carries `is_active` and the server takes an optional lost-goal callback that fires once per dropped goal from the node's spin, and the sketch stops the work the handle no longer tracks. Each departure from rclcpp is named and justified: no heap and no `shared_ptr` anywhere, so requests, responses, goals and handles pass by reference and the server owns its single goal handle; no UUID parameter in the goal callbacks, since the bridge owns the goal UUIDs and the wire carries `goal_seq`; no `ACCEPT_AND_DEFER`, since one active goal per action leaves no queue; futures replaced by a response callback on the client, since dispatch happens in `spin_some` like the subscribers. Static X-macro rows map 1-to-1 to the runtime declarations, with `::` in C++ rows and generated C names in C rows. Callbacks live in the C++ layer as with the subscribers, so the core stays free of function pointers.

### Remapping from a launch file

The bridge creates its publishers and subscriptions under the names the MCU announces. ROS 2 applies remapping and namespace rules when a node creates a topic, so the standard launch syntax works with no extra code:

```python
Node(
    package='r2s_bridge',
    executable='bridge',
    namespace='robot1',
    parameters=[{'port': '/dev/ttyACM0', 'baud': 115200}],
    remappings=[('battery', 'power/battery')],
)
```

The bridge launch file carries the same two knobs as arguments, so
users who prefer flags over scoping actions write:

```console
ros2 launch r2s_bridge r2s_bridge.launch.py namespace:=robot1 remappings:=battery:=power/battery
```

Empty values keep the root namespace and rename nothing. `PushRosNamespace`
and `SetRemap` around the inclusion stay the equivalent scoping route.

### Announced name policy

Every name the firmware announces resolves relative to the bridge node's
namespace ([SES-40]). An absolute or empty name is refused with the kind's
name-conflict STATUS verdict and an error log telling the user to announce
a relative name and use a ROS remapping to expose it elsewhere; a `~` name
stays allowed, since it resolves under the node's own namespace. There is
no opt-in for absolute names.

A built-in denylist of graph-critical names is enforced for every endpoint
kind and direction ([SES-41]): `rosout`, `diagnostics`, `parameter_events`,
the node parameter service names (`describe_parameters`,
`get_parameter_types`, `get_parameters`, `list_parameters`,
`set_parameters`, `set_parameters_atomically`) and the node logging service
names (`get_loggers`, `set_logger_levels`), matched on the first name
segment past an optional `~/`. The bridge creates its own `/diagnostics`
publisher at startup, so its diagnostics path never depends on a name the
firmware announces.

An optional `names.allow` list restricts endpoints by direction, name and
type ([SES-42]): each entry is `<direction>:<name>:<type>` with direction
`pub`, `sub`, `srv`, `cli` or `act`, for example
`pub:battery:std_msgs/msg/Float32`. An empty list allows everything; any
other announced endpoint is refused with the kind's name-conflict STATUS
verdict and an error log. Every refused name appears in `/diagnostics`
with its verdict ([SES-43]).

A name or type carrying a NUL byte is refused the same way, for every
endpoint kind and direction ([SES-49]): a NUL truncates the MCU's own
string, so the announcement can never name what the MCU means. Every
announced name is then validated with the ROS name validator before any
endpoint exists ([SES-50]): an invalid name such as `a//b` is refused
with the kind's name-conflict STATUS verdict and an error log.
Validation runs on the expanded name, after the node's remappings, so a
`~` name stays allowed and a remapped name is judged by the name it
claims. Name conflicts are detected on that resolved, remapped ROS name
rather than on the raw announced string ([SES-51]): two announcements
that resolve to one ROS name conflict even when their spellings differ,
and the second announcement of a type the bridge resolves gets STATUS 3.

## Code generator and packaging

*Status (0.1.0): built: `generate`, `check`, `bundle`, `vectors` and `version`, with snapshots for Jazzy, Lyrical and Rolling, plus the rosidl plugin wrapper (`rosidl/r2s_rosidl`) and `.action` support with Goal, Result and Feedback hashes in #317.*

`r2s-gen` is a standalone Python tool (pip-installable, with no ROS installation required). It parses the `.msg` grammar itself, since `rosidl_parser` ships only with a ROS installation and the bundled snapshots make the ROS-free path complete. Its inputs are `.msg` files and `r2s.yaml`. Its outputs are C99 headers and sources; the C++ headers and the compact-mode node map are specified and not emitted yet, and the generator refuses both rather than writing something incomplete. It also builds the bundled Arduino library (common types with the chosen bounds in `BUNDLE_BOUNDS`) that the X-macro path uses. Outputs are laid out to be usable as:

- an Arduino library, the default path;
- a PlatformIO library;
- a CMake or Makefile include for bare-metal and vendor toolchains;
- an epic-hal module (serial and tick) for PIC (Phase 5).

The generator targets a ROS distro explicitly (`distro:` in the config, default `jazzy`), because type hashes can differ between distros. It bundles a `common_interfaces` snapshot per supported distro. A thin rosidl plugin (`rosidl/r2s_rosidl`) wraps it for users who want generation inside `colcon build`: a firmware package calls `r2s_generate_firmware(CONFIG r2s.yaml)` and the build runs `r2s-gen generate --layout cmake`. A buildfarm release of the bridge, the generator and a bundle of the standard messages stays future work; until then each release ships its artifacts on GitHub (see the [release policy](releasing.md#artifacts)).

## Host bridge

*Status (0.2.0): built: full-mode handshake, generic pub/sub, packed-to-CDR conversion, Uno boot handling, log forwarding, time-sync estimation, the reliable channel, rate limiting, launch namespace and remapping arguments, parameters in #155, services in #156. Status (0.4.0): built: the bridge action server in X10c (#319).*

- C++ (rclcpp), packaged as a component so several bridges (one per serial port) can share a process. The framing gives each link its own framer instance, so one process serves up to 16 live links (#122).
- Generic publishers and subscriptions, plus introspection-based conversion from packed to CDR.
- Serial I/O behind a small interface; termios first (research ticket R8).
- Board quirks handled explicitly: opening a Uno's port toggles DTR and resets the board, and the bootloader runs for up to about 2 s. The bridge stays transmit-silent for `boot_wait_ms` after opening the port, recording HELLOs until the wait expires, so it does not talk to the bootloader. `hupcl:=false` avoids the reset where the adapter allows it.
- MCU log frames are forwarded to the bridge's logger under a child name (`<node>.mcu`), so they appear in `/rosout`.
- Compact mode: refused for now. The node map is neither generated nor loaded, and a compact HELLO is rejected with that reason.
- P1 parameters: the MCU declares name, type and default in the handshake. The bridge declares them as ROS parameters on its own node, so `ros2 param set` works, and pushes changes to the MCU over the reliable channel.
- P1 services: generic client and service APIs differ by distro (research ticket R4). If they are missing on a supported distro, fall back to introspection-based typed services there.
- P1 actions: generic action server and client APIs differ by distro (research ticket R14). If they are missing on a supported distro, fall back to assembling from generic services and topics or the rcl action API there.

## Portability notes (AVR now, PIC last)

*Status (0.3.0): built: AVR Uno and Mega, CH32V003, STM32F103 and RP2040; planned: PIC on epic-hal in Phase 5.*

Validation is Arduino Uno + Mega (AVR) with open-source tools for the first phases. PIC work comes in the last phase, built with epic-cc on epic-hal, but the PIC16 constraints shape the portable core now (see "Two zones").

Constraints that shape the core. Most of them also make it leaner on AVR.

| Constraint | Consequence for ros2serial |
| --- | --- |
| Small hardware call stack on PIC (8 levels classic, 16 on PIC14E; an ISR uses some) | No recursion, bounded nesting, iterative codec; epic-cc rejects programs that overflow the stack |
| Indirect calls lowered to compare-and-call chains on small 8-bit compilers | No function pointers in the core; static dispatch through a generated `switch` |
| No recursion on small-part compilers | Codec interpreter is iterative with an explicit nesting stack of generated depth |
| `double` is 32 bits on default AVR, epic-cc and common PIC toolchains | Narrow forced by the build |
| 64-bit arithmetic slow or incomplete on 8-bit targets | 64-bit fields move as bytes; no 64-bit arithmetic in the core |
| Float is a large software library on 8-bit targets | No float arithmetic in the core |
| No varargs / no stdio on small-part toolchains | Per-type logging API |
| Constant data lives in flash, and on AVR `const` alone does not keep it there | `R2S_FLASH` and `R2S_FLASH_READ_BYTE()` port macros; separate flash-string entry points |
| Banked RAM: on classic PIC14 every object must fit one bank (about 80 bytes) | Tier S reference is PIC14E (linear addressing); 877A limited to small frames |

**Testing.** The conformance vectors run on host builds and on simavr for AVR (328P/2560). PIC end-to-end tests run under MPLAB SIM through epic-hal's mdb gate in Phase 5; until then, an advisory CI job compiles the core with epic-cc so PIC-hostile code is caught early.

## Quality bar

*Status (0.1.0): built: spec with vectors, conformance suite, fuzzing, budgets and stack tracking in CI; planned: the hardware-in-the-loop checklist in #95.*

What "professional" means in concrete terms:

- **Specification:** a protocol document versioned independently of the code, with byte-level test vectors for every frame type.
- **Conformance suite:** the same vectors run against the C core (host build, simavr for 328P/2560), the Python reference and the bridge; PIC joins in Phase 5.
- **Fuzzing:** the rCOBS decoder, the CRC, the framer, the session and the codec interpreter (with every descriptor) are fuzzed with libFuzzer on a host build. No input may crash, hang or write out of bounds.
- **C hygiene:** `-std=c99 -pedantic -Wall -Wextra -Werror`, cppcheck in CI, no undefined behavior (UBSan on host builds). The code follows a MISRA-inspired subset; certification is not a goal.
- **Determinism:** no malloc, no recursion, no function pointers in the core, bounded loops and nesting. Flash, RAM and worst-case stack usage per configuration and per toolchain are reported in CI and tracked over time.
- **C++:** both registration paths compiled in CI with avr-g++ under the subset rules; the static path also with epic-cc from Phase 2 (advisory).
- **Versioning:** semver for the libraries and a protocol version checked in the handshake.
- **Hardware in the loop:** Uno + Mega, starting with the Uno.

## 8-bit gotchas

The tier M budget is 2 KB of RAM (ATmega328P; Mega gives headroom at 8 KB).

- **`double` is 32 bits** on default avr-gcc and small-part compilers. Handled by forced narrow topics.
- **`const` is not flash on AVR.** Constant data and string literals are copied to RAM unless placed with `PROGMEM`. Handled by the `R2S_FLASH` macros and flash-string logging.
- **64-bit integers** are slow on 8-bit cores and incomplete on some toolchains. Kept out of the core; byte-array fallback for message fields.
- **Imu is the stress case:** about 150 bytes narrow and about 300 at full width. Use it to size the defaults and document the trade-off.
- **Bandwidth:** 115200 baud carries about 11.5 KB/s. A narrow Imu at 50 Hz uses about 65% of it, and 100 Hz does not fit. At 16 MHz, 115200 baud has a 2.1% rate error, while 250000, 500000 and 1000000 are exact. 115200 stays the default for compatibility; the faster rates are tested and documented.
- **Arduino's stock RX buffer is 64 bytes**, which fills in about 5.5 ms at 115200. Call spin often, keep host-to-MCU topics keep-latest and rate-limited, or use the bare-metal ISR port.
- **The Uno resets when the port opens** (DTR), then runs its bootloader. The bridge waits for the MCU's `HELLO`.
- **The Uno's 328P clock is a ceramic resonator**, off by up to thousands of ppm. Time sync corrects drift.
- **USB-serial latency:** the FTDI latency timer, the 16U2's USB CDC firmware and CH340 clones affect time sync, not only throughput.
- **No entropy source on small parts.** The host assigns the session token at the handshake, so the MCU needs no random source and no EEPROM counter.

## Plan

*Status (0.3.0): built: Phases 1 and 2 and the Phase 3 channels and ports; planned: Phase 4 release work and Phase 5 PIC.*

Each phase ends in a decision gate and a publishable artifact.

**Phase 0: research and spike (in parallel)**
- *rosserial archaeology:* feature catalog, RAM cost per publisher and subscriber, how time and reconnection really worked, known failure modes. Validates the parity table.
- *Prior art sweep:* ROS Discourse, GitHub, ROBOTIS ros2arduino, micro-ROS on small parts, zenoh-pico over serial, community rosserial-like ports, any ROS 2 host for the original rosserial protocol. Explicit conclusion on whether to proceed.
- *Hardware spike (throwaway, in `scratch/`):* handwritten Float32 and Twist over rCOBS on a real Uno, with a minimal host script. Measures flash, RAM and link behavior against the tier M targets before tickets depend on them.
- *Gate:* go or no-go, tier M targets confirmed or adjusted. *Artifact:* a "state of serial MCUs in ROS 2" post.

**Phase 1: vertical slice (AVR)**
- C core: rCOBS, CRC, minimal session, codec interpreter with handwritten descriptors for Float32 and Twist.
- `r2s-gen` producing those same descriptors plus the topic table and dispatch, compared byte for byte against the handwritten ones; the X-macro header for the bundled types.
- Static C++ API on top of the X-macro list.
- Bridge: handshake (full mode), generic pub/sub, introspection conversion, Uno boot handling.
- CI: host build plus simavr running the conformance vectors.
- *Demo:* teleop `cmd_vel` to a real Uno/Mega and a Float32 back, on Fast DDS and on rmw_zenoh, from a sketch built in the Arduino IDE.
- *Gate:* end-to-end works. *Artifact:* demo video and repository made public.

**Phase 2: measure, harden, rosserial compatibility**
- Framing and CRC benchmark on AVR (Uno/Mega): rCOBS vs COBS vs SLIP vs rosserial style; CRC variants. Flash, RAM, cycles per byte, recovery time.
- Encoding benchmark: packed vs CDR vs MAVLink as a baseline, for Float32, Twist, Range, Imu, JointState.
- P0 complete: logging, time sync with measured accuracy, reconnection and reset detection, Range, Imu, JointState with bounds.
- The rosserial migration guide, "port your rosserial sketch".
- Fuzzing, the protocol spec v1.0, flash, RAM and stack tracking, the baud-rate matrix, the advisory epic-cc compile job.
- *Gate:* P0 complete and tier M budgets met. *Artifact:* benchmark write-up, the spec, and a rosserial migration post.

**Phase 3: 32-bit ports and P1**
- 32-bit ports: CH32V00x (tier M proof on a modern toolchain) + one small STM32 for tier M/L; RP2040 for tier L; ESP32, S3 and C3 built in CI via the Arduino layout (no WiFi transport in v1).
- Parameters, services, actions, the reliable channel, PlatformIO packaging, rosidl plugin wrapper.
- *Demo:* the same sketch on Uno, Mega and a 32-bit board, all publishing into the same ROS 2 graph.
- *Gate:* release candidate.

**Phase 4: release and community**
- Buildfarm release of the bridge and generator, Arduino Library Manager entry, docs site, the final "port your rosserial sketch" guide, Discourse announcement.
- Possible move into a community organization (ros-drivers or similar) if the project grows into one.
- *Artifact:* 1.0 release and announcement.

**Phase 5: PIC**
- PIC port on epic-hal, built with epic-cc: tier S on PIC16F1938 class (compact handshake), tier M on PIC18F2455/4550 (C API and static C++).
- PIC end-to-end tests under MPLAB SIM; XC8 builds optional.
- PIC16F877A as a Float32-only stretch goal.
- *Demo:* the same static-API sketch on a Uno and a PIC18, then a PIC16, publishing into the same ROS 2 graph.
- *Artifact:* a cross-board post (ros2serial on epic-hal).

**Other proposed targets (to adjust with Phase 1 data)**

| Metric | Target |
| --- | --- |
| Framing + CRC on AVR | < 1 KB flash, < 50 B RAM (excluding the RX frame buffer; no TX buffer) |
| Recovery after corruption | Next frame after the next 0x00 |
| Time sync accuracy | within 1 ms at 115200 baud, judged by the median of the ten least delayed stamps in up to three ten second windows, with a 5000 ppm clock error |
| Reset detection | Within one heartbeat period (500 ms by default) |

## Open decisions and risks

Each open decision has a default. Tickets use the default until the decision is made; changing a default later is its own ticket.

| Decision | Default until decided | Decided by |
| --- | --- | --- |
| Project name and C prefix | Repository `ros2serial`, C prefix `r2s_`, ROS packages `r2s_*`. The name was floated in 2018 for an unreleased rosserial rewrite (R2) | Maintainer, before Phase 4 |
| Message type names in C headers (`__` is reserved in C++) | `std_msgs__msg__Float32` in C; C++ code uses namespace aliases | Maintainer, before the C++ API ticket |
| CRC variant | CRC-16/MCRF4XX | Research ticket R7; the numbers are in [the framing benchmark](benchmarks/framing-crc.md) |
| Type hash truncation on the wire | 8 bytes | Confirmed by spec ticket S2 |
| Narrow per field or per topic (64-bit-`double` targets only) | Per topic | Maintainer, after the Phase 2 encoding benchmark |
| Serial library for the bridge | Plain POSIX `termios` behind a small interface | Research ticket R8 |
| Generic service support per distro | Use generic APIs where present, introspection-based typed services elsewhere | Research ticket R4 |
| Generic action support per distro | Use generic action APIs where present, assembled from generic services and topics or the rcl action API elsewhere | Research ticket R14 |
| Bounds of bundled Arduino types | Strings 16, `frame_id` 16, JointState up to 6 joints | Maintainer, after R1 and the Phase 2 benchmarks |
| Default baud rate | 115200 | Maintainer, after the Phase 2 baud matrix |

Decided since v2: MIT for every component, personal repository, runtime registration on gcc targets only, PIC in the last phase with epic-cc as its primary toolchain.

| Risk | Mitigation |
| --- | --- |
| Scope grows from trying to be universal | Tiers with explicit feature sets; AVR first, PIC last, PIC-enabling rules kept cheap |
| Packed layout and bridge conversion drift apart | Single written spec; the conformance vectors run on all sides in CI |
| The two registration paths drift apart | Every end-to-end scenario runs on both paths |
| rCOBS is less familiar than COBS | Exact spec, vectors, Python reference; the Phase 2 benchmark compares it with COBS |
| Introspection conversion is slow for large messages | Measure in Phase 2; cache per-type conversion plans |
| Config feels like friction compared with rosserial | X-macro path with bundled types, and the migration guide |
| 8-bit compiler gaps block the PIC port | epic-cc is maintained by the same author; gaps become epic-cc tickets with minimal repros |
| Prior art exists that was not found | Phase 0 sweep before investing in code |
| Low demand as 32-bit MCUs get cheaper | Validate early; the value is the experience and robustness, not only size, and the core also runs on 32-bit MCUs |

---

# Part II: Implementation specification

## Repository layout

One repository, one colcon workspace root. Every directory has its own tests next to its code. Every directory colcon discovers is a ROS package or is ignored: a standalone CMake tree that is not meant to be built as a package carries a `COLCON_IGNORE` marker and keeps building through its own entry point. The mutation harness keeps building through `scripts/run-mutation.sh`, the example firmware through `scripts/build-examples.sh`, and the posix virtual MCU through `ports/posix/run.sh`. `scripts/test_colcon_workspace.py` pins this shape, so a new plain CMake project cannot silently join a whole-workspace build such as the build farm dev job.

```
ros2serial/
├── AGENTS.md                 conventions for agents and contributors (summarizes this Part II)
├── CLAUDE.md                 symlink to AGENTS.md, for the tools that read that name
├── Makefile                  only entry point: bootstrap, image, shell, test, pre-pr-check, help
├── Dockerfile                base/dev/ci(=dev)/release stages; versions pinned via ci/versions.env
├── .githooks/                pre-commit, commit-msg, pre-push (installed by make setup-hooks)
├── scripts/                  ci-test.sh, pre-pr-check.sh, prose_check.py, lint-python.sh, helpers + test_*.py
├── Taskfile.yml              the stale-task graph; pyproject.toml (ruff), conftest.py, cliff.toml (git-cliff)
├── docs/                     user documentation (published as the docs site)
├── CHANGELOG.md              generated by cut-release.yml from the Conventional Commits
├── CONTRIBUTING.md           the contributor path; AGENTS.md holds the normative rules
├── QUALITY_DECLARATION.md    REP-2004 self-assessment
├── SECURITY.md               private vulnerability reporting policy
├── VERSION                   the one semver for the repository
├── README.md                 the walkthrough
├── LICENSE                   MIT
├── ci/                        pinned versions (versions.env), the PIC canary baseline
├── docker/                   image layers: bigendian, esp32-qemu, mutation
├── mutation/                 nightly mutation inputs: the ROS-free bridge harness, equivalent.yaml
├── spec/
│   ├── protocol.md           the normative protocol specification (grows from Part I + this Part II)
│   ├── schema/               vector file schemas, checked by tools/vectors_check.py
│   └── vectors/              conformance vectors (YAML), the single source of truth for every codec test
│       ├── crc/  rcobs/  varint/  frames/  messages/  session/  time/
├── core/                     r2s_core package: C99 MCU core (no ROS, no hardware)
│   ├── package.xml           the r2s_core ROS package, installed for the bridge and the generator
│   ├── include/r2s/          public headers: r2s.h, r2s_session.h, r2s_topics.h, r2s_port.h, r2s_arch.h, r2s_codec.h, r2s_error.h, r2s_varint.h, r2s_tx.h and the channel headers r2s_time.h, r2s_params.h, r2s_services.h, r2s_actions.h, r2s_rx.h; r2s_crc.h, r2s_rcobs.h and r2s_framer.h, shared with the bridge
│   ├── host/                 host-only test shims beside the MCU-pure core
│   ├── src/                  crc.c, rcobs.c, varint.c, framer.c, tx.c, session.c, time.c, log.c, rx.c, codec.c, topics.c, actions.c, services.c, params.c, error.c
│   ├── framing/              host framing library (crc, framer, rCOBS) the bridge links
│   ├── tests/                Unity unit tests, vector runner, CMakeLists.txt
│   └── fuzz/                 libFuzzer targets and seed corpora
├── cpp/                      r2s_cpp package: C++ layer with runtime API (r2s/runtime.hpp), per-message headers and the static API (ros2serial.hpp)
├── gen/                      r2s-gen: Python package (pip) and ament_python package (ROS); the wheel carries no firmware trees
│   ├── r2s_gen/              cli.py, config.py, msgs.py, bounds.py, emit.py, formatting.py, descriptors.py, topics.py, services.py, actions.py, cpp.py, static_api.py, layouts.py, bundle.py, typelib.py, limits.py, arduino.py, vectors.py, typehash.py, version.py, wire.py, docs.py, reference/ (Python reference codec), schema/, snapshots/
│   └── tests/                pytest: unit, golden-file, property-based
├── rosidl/
│   └── r2s_rosidl/           the colcon plugin wrapping the generator for firmware packages
├── bridge/
│   ├── r2s_bridge/           C++ rclcpp component + executable, launch/, config/; links the installed r2s_core framing library
│   └── r2s_bridge_tests/     launch_testing integration tests (ROS package, test-only)
├── ros2serial/                the umbrella package: one install for the bridge, the generator and the firmware shares
├── ports/
│   ├── posix/                host "virtual MCU" over a pty: used by integration tests and fuzzing
│   ├── arduino/              r2s_arduino package: Arduino library glue (Serial, millis)
│   ├── avr/                  planned bare-metal AVR glue (placeholder)
│   ├── ch32v/                CH32V003/CH32V002 glue on the vendored ch32fun base, host-tested, budgeted
│   ├── stm32/                STM32F103 glue
│   ├── rp2040/               RP2040 glue
│   ├── common/               firmware shared by the stm32 and rp2040 ports
│   ├── template/             the skeleton a new port copies (see docs/04-porting.md)
│   └── epic-hal/             PIC18F4550 serial and tick glue, host-tested in CI
├── examples/                 one directory per example, each built in CI
├── tests/
│   ├── e2e/                  shared end-to-end scenarios, run against posix and simavr (MPLAB SIM in Phase 5)
│   └── harness/              simavr UART-to-pty harness (the fault-injecting pty proxy lives in tests/e2e/e2e_support/)
├── tools/                    budget, vector, spec, coverage, snippet, site and fuzz tooling (size_report, budgets_table, vectors_check, spec_coverage, zone_check, taskfile_coverage), each with its test_*.py beside it, plus vendor/ and mermaid-check/
├── scratch/                  gitignored per-ticket experiments; nothing ships
├── benchmark/                AVR harness code behind docs/benchmarks/ (never shipped)
└── .github/                  workflows/ (ci, nightly, release) and actions/dev-image/
```

**Code reuse between MCU and host.** The bridge links the `r2s_core::r2s_core_framing` library: `core/src/crc.c`, `framer.c` and `rcobs.c` compiled for the host and installed by the `r2s_core` package, which the bridge finds with `find_package(r2s_core)`. Framing, rCOBS and CRC therefore have a single implementation. Lengths stay on each side: the MCU codec and the bridge converter each decode varints. The host session logic is separate C++. The generator stages the same sources from the installed `r2s_core`, `r2s_cpp` and `r2s_arduino` shares when it assembles an Arduino library, so every package builds from its own directory.

**The rCOBS encoder is a stream.** `r2s_rcobs_encode_byte()` takes one byte and writes the bytes it produces, at most two, so the MCU serializes, computes the CRC and encodes in one pass with no TX buffer. `r2s_rcobs_encode_end()` writes the last code byte; the delimiter is the framer's. The decoder takes the encoded frame in a buffer and writes the decoded frame over it, right aligned, so it needs no second copy.

## Engineering conventions

| Area | Convention |
| --- | --- |
| C (core) | C99, `-std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow`, `uncrustify` (ament style, config in repo), `stdint.h` types only, no `int`/`long` in interfaces, no 64-bit types, no function pointers, no recursion, no malloc, no VLAs, no float arithmetic, no `printf` |
| C++ (MCU layer) | C++11, the epic-cc subset (see Part I), `-fno-exceptions -fno-rtti`, no virtuals, stored callbacks live in this layer only, never in `core/` |
| Zone boundary | `tools/zone_check.py` fails CI if anything under `core/` includes from `cpp/`, uses a function pointer type, or calls a float operation (checked on the object files) |
| C++ (bridge) | C++17 (Jazzy's baseline), `ament_lint_auto` (cpplint, uncrustify, cppcheck), ROS 2 style |
| Python | 3.10 or newer, `ruff` (lint + format), `mypy` over `gen/r2s_gen`, `pytest`, `hypothesis` |
| Commits | Conventional Commits (`feat(core): ...`, `fix(bridge): ...`, `test(gen): ...`); changelog with git-cliff; details in `AGENTS.md` |
| Branches and PRs | `master` is the default branch; one ticket per PR in a `.worktrees/` worktree, never on `master`; branches named `<type>/<issue>-<slug>`; each PR is squashed into one commit on `master`, and the PR title is that commit's subject; no PR is stacked on another; CI must be green; the PR body carries `Closes #N` and a `## Review` section (see `docs/01-testing.md`) |
| Versions | One semver for the whole repository (`VERSION`, bumped only by `cut-release.yml`) plus the protocol version (`R2S_PROTOCOL_VERSION`, currently 5); the [release policy](releasing.md) states the distros, cadence and version rule |
| Licenses | MIT for everything |
| Docs | Every public function has a doc comment; every PR that changes behavior updates `spec/protocol.md` or `docs/` in the same PR |

## Engineering practices

The workflow, tooling and writing rules (Makefile, Docker image, hooks, worktrees, review gate, takeoff ritual, commit hygiene, CI workflows, releases, comment and docs rules) are in `AGENTS.md`, the normative rulebook. Most of them come from epic-cc.

## Protocol details

`spec/protocol.md` is the normative form of this section, with an ID on every rule; where the two differ, the spec wins and this section is fixed. All multi-byte integers are little-endian. "string" means varint length followed by bytes, without a terminator. Sizes are in bytes. Varints are at most 3 bytes and 65535, in their shortest form only.

### Frame and limits

- `frame = rCOBS(topic_id u8 | seq u8 | payload | crc16 u16) 0x00`, as in Part I.
- `crc16` is CRC-16/MCRF4XX (width 16, polynomial 0x1021, reflected input and output, init 0xFFFF, no final XOR; check value of `"123456789"` is `0x6F91`) over `topic_id`, `seq` and `payload`, stored little-endian. The receiver computes the same CRC over the whole decoded frame, CRC included, and accepts it when the result is 0.
- `seq` is one counter per `topic_id` per direction. It starts at 0 after each handshake and wraps at 255. A gap on a user topic counts lost frames but does not drop the frame.
- The maximum unencoded frame (`topic_id` to `crc16`) is set at build time (`R2S_MAX_FRAME`, generated) and announced in `HELLO`. The protocol allows up to 65277, so the encoded frame and its delimiter fit in 65535 bytes and a 16-bit index. The host never sends a frame larger than the MCU announced; the host's own limit is 65277 and is not announced. A receiver buffers up to the encoded bound of its limit (`n + n / 254 + 1`).
- Every build names `R2S_MAX_FRAME`: a translation unit compiled without it fails with an error naming the flag, because the buffers it sizes and the number the handshake announces must be one value. A generated library emits `r2s_config.h` beside its sources, which the core's `r2s_arch.h` picks up through `__has_include`, so every route that compiles a staged library needs no flag at all; a `-D` on the command line still wins, because each limit in that file keeps its guard. `docs/firmware.md` says where each route sets it.
- A frame shorter than 4 bytes after decoding, with a bad CRC, with an invalid rCOBS code, or longer than `R2S_MAX_FRAME`, is dropped and counted. A decoded frame over the limit that still fits the encoded buffer counts in `dropped_frames` alone, because `rx_overflows` counts the buffer bound ([HB-6]). Below a limit of 254 the case cannot arise: the encoding of a longer frame is always over the bound.
- A receiver starts as if it had just seen a `0x00`, and two consecutive `0x00` bytes (an empty frame) are ignored without counting, so a sender may send a `0x00` before a frame to flush a partial one off the line.

### rCOBS

Encoding of a byte string `D` (the delimiter is appended afterwards by the framer):

```
n = 1
for each byte b of D:
    if b == 0:  emit n; n = 1
    else:       emit b; n = n + 1
                if n == 0xFF: emit 0xFF; n = 1
emit n
```

Decoding of an encoded string `E` (without its delimiter) runs from the end. Read the last byte as a code `c` (0, or more than `c - 1` bytes before it, is an error; a last code of 0xFF is an error too); the `c - 1` bytes before it are data; the group before it, if any, is followed by a 0x00 in the output unless its own code is 0xFF. Writing the output from the end of the buffer backwards decodes in place, with the result right-aligned.

The encoding is deterministic: 254 non-zero bytes at the end of a frame produce a trailing empty group (`... FF 01`). Decoders accept exactly this encoding.

### System channels

The first payload byte of IDs 0, 1, 3, 7 and 8 is an opcode.

**ID 0, control**

| Opcode | Name | Direction | Payload after the opcode |
| --- | --- | --- | --- |
| 0x01 | HELLO_REQ | host → MCU | `protocol_version u8` |
| 0x02 | HELLO | MCU → host | `protocol_version u8, handshake_mode u8 (0 full, 1 compact), session_token u32, max_frame u16, rx_capacity u16, tick_hz u32, features u8, topic_count u8, param_count u8, service_count u8, action_count u8`, then `node_name string` (full) or `node_name_hash u32` (compact) |
| 0x03 | TOPIC_REQ | host → MCU | `index u8` (0 to topic_count − 1) |
| 0x04 | TOPIC | MCU → host | `index u8, topic_id u8, flags u8, type_hash[8]`, then `type_name string, topic_name string` (full) or `topic_name_hash u32` (compact) |
| 0x05 | TOPIC_STATUS | host → MCU | `topic_id u8, status u8 (0 ok, 1 unknown type, 2 hash mismatch, 3 name conflict)` |
| 0x06 | READY | host → MCU | `token u32` (nonzero, assigned for the handshake) |

- `features` bits: 0 time, 1 log, 2 params, 3 reliable channel, 4 `double` is 32 bits (informational), 5 runtime topic registration (informational), 6 services, 7 actions. Bits 6 and 7 are set only with bit 3. No bit is reserved anymore.
- `flags` bits: 0 direction (0 = the MCU publishes, 1 = the MCU subscribes), 1 narrow_float64, 2 keep_latest, 3 reliable. The other bits are reserved. The flags are the truth for the wire; bit 1 is always set on a build whose `double` is 32 bits.
- `rx_capacity` is the size of the MCU's RX frame buffer.
- `tick_hz` must be `1000 × k` with `k` a divisor of 10^6 (1 kHz, 10 kHz, 100 kHz and 1 MHz are typical), so the MCU converts ticks to nanoseconds with integer math.
- Name hashes in compact mode are FNV-1a 32-bit over the UTF-8 name. Confirmed by spec ticket S2.
- Each topic is requested and sent one at a time, so a tier S MCU never needs a buffer larger than one TOPIC frame.

**ID 1, time**

| Opcode | Name | Direction | Payload after the opcode |
| --- | --- | --- | --- |
| 0x01 | PING | host → MCU | `ping_id u8` |
| 0x02 | PONG | MCU → host | `ping_id u8, tick u32` (tick at which the PING frame's delimiter arrived) |
| 0x03 | CORRECTION | host → MCU | `tick0 u32, sec i32, nanosec u32, drift_ppm i16` |

MCU time computation, all in 32-bit integers (`k = tick_hz / 1000` ticks per millisecond, `p = 10^6 / k` nanoseconds per tick):

```
e   = tick - tick0                       (unsigned, wraps correctly)
ms  = e / k;  r = e % k
if ms > R2S_TIME_MAX_ANCHOR_MS: time is unsynced
sec = sec0 + ms / 1000
ns  = nanosec0 + (ms % 1000) * 1000000 + r * p     (fits u32, < 2 * 10^9)
normalize ns into [0, 10^9) by carrying into sec
ns  = ns + ms * drift_ppm                          (|ms * drift_ppm| <= 2 * 10^8, fits i32)
normalize again
```

`R2S_TIME_MAX_ANCHOR_MS` defaults to 10000 and `drift_ppm` is limited to ±20000. `drift_ppm` is the number of nanoseconds of ROS time to add per nominal millisecond of MCU time.

**ID 2, log** (MCU → host): `level u8` (ROS severities: 10 debug, 20 info, 30 warn, 40 error, 50 fatal), `text string`, `value_kind u8` (0 none, 1 u16, 2 i16, 3 u32, 4 i32, 5 f32), then the value if present.

**ID 3, parameters**: PARAM_REQ, PARAM_DECLARE, PARAM_SET and PARAM_STATUS as `spec/protocol.md` section 7.6 gives them.

**ID 4, heartbeat**: host → MCU has an empty payload. MCU → host carries `rx_frames u16, crc_errors u16, rx_overflows u16, dropped_frames u16`, all wrapping counters. `rx_frames` counts the frames the MCU accepted, `crc_errors` the ones it dropped for a bad CRC, `rx_overflows` the ones that did not fit its buffer, and `dropped_frames` every frame it dropped, whichever rule dropped it.

**ID 5, error report** (MCU → host): `code u8, topic_id u8, count u16, field u8`. Codes: 1 bound violation on decode, 2 unknown topic ID, 3 RX overflow, 4 frame too large, 5 send while not connected (reported once per connection), 6 TX busy (reported once per second at most). `count` is the number of times the error occurred since the last error report of that code, and it wraps at 65535; a code that is rate-limited is counted the same way and reported no more often than that. `field` is the index of the offending field in depth-first declaration order over the type's field definitions (array elements are not counted separately), or 0xFF when not applicable. An index above 255 is reported as 255. The bridge computes the same order with introspection and logs the field path.

**ID 6, reliable-channel ack**: `channel u8, rel_seq u8` as `spec/protocol.md` section 7.7 gives it.

**ID 7, services**: SVC_QUERY, SVC_DECLARE, SVC_STATUS, SVC_REQUEST and SVC_RESPONSE as `spec/protocol.md` section 7.8 gives them. Requests carry `req_id` and responses echo it; the walk, the statuses and the timeouts follow the same section.

**ID 8, actions**: ACT_QUERY, ACT_DECLARE, ACT_STATUS, ACT_GOAL, ACT_GOAL_RESP, ACT_CANCEL, ACT_CANCEL_RESP, ACT_FEEDBACK and ACT_RESULT as `spec/protocol.md` section 7.9 gives them. Goals are named by (action index, `goal_seq`) with the bridge owning the ROS UUIDs; feedback stays best effort; one goal runs per action.

### State machines

**MCU**

```
BOOT ──init, send HELLO──► ANNOUNCING ──READY──► CONNECTED
                              ▲   │                  │
                              │   └─ every 1 s with no host traffic: send HELLO
                              └──────── link timeout, or HELLO_REQ received ─┘
```

- ANNOUNCING: replies to HELLO_REQ with HELLO and to TOPIC_REQ with TOPIC; stores TOPIC_STATUS per topic; answers any other host frame (heartbeat, user topic) with HELLO, at most once per 100 ms; ignores user topic frames otherwise; `r2s_publish_*` returns `R2S_ERR_NOT_CONNECTED` and sends nothing.
- CONNECTED: sends a heartbeat every `R2S_HEARTBEAT_MS` (default 500); publishing works for topics with status ok.
- Link timeout: no valid frame from the host for `R2S_LINK_TIMEOUT_MS` (default 2000).
- `session_token` lives in MCU RAM: 0 after every boot, the last READY token afterwards. The HELLO echoes it.

**Host**

```
DISCONNECTED ──port open──► BOOT_WAIT ──boot_wait_ms──► HANDSHAKING ──all topics resolved, READY sent──► CONNECTED
     ▲                                                               ▲                                               │
     └── port error ─────────────────────────────────────────────────┴──── link timeout or reset detected ────────────┘
```

- DISCONNECTED: tries to open the port every `reconnect_period_ms` (default 1000).
- BOOT_WAIT: after opening the port, stays transmit-silent for `boot_wait_ms` (default 2500): a HELLO that arrives during the wait is recorded with the newest winning and nothing is sent, and at the wait's expiry the walk starts from the recorded HELLO, or with HELLO_REQ when none was seen, so a board reset by DTR is not talking to its bootloader.
- HANDSHAKING: sends HELLO_REQ every 500 ms until HELLO arrives. Rejects a protocol version it does not support, and logs an error naming both versions. Then, for each index, sends TOPIC_REQ with a 200 ms timeout and 3 retries. Resolves the type support, checks the hash, sends TOPIC_STATUS, creates or reuses the publisher or subscription. Walks parameters, services and actions the same way, bounded by the HELLO counts and the `max_params`, `max_services` and `max_actions` caps, with a 10 s total handshake deadline, and finally sends READY with a nonzero token assigned for the handshake.
- CONNECTED: heartbeat every 500 ms, time sync (see below), forwarding.
- Reset detected: a HELLO arrives while connected, or a HELLO carries no token or a different token than the one recorded.
- On re-handshake, publishers and subscriptions are kept if the new topic table is identical to the previous one. Otherwise they are destroyed and recreated.

**Time sync on the host.** Right after READY, 8 PINGs 50 ms apart, but only when the MCU announced the time feature bit. Then one PING every `time_sync.period_ms` (1000 for the first 10 s, then the parameter's value, default 5000). The estimator keeps a sliding window of the 16 most recent samples, fits ROS time against the MCU tick, and uses the lowest round trip ones for the offset. The offset is the ROS time at MCU tick zero, so the drift carries the anchor on its own and the phase stays put. It sends a CORRECTION after the initial burst, whenever the estimate moves by more than 100 µs, and at least every 5 s.

## Codec descriptors

The generator emits, for each message type used, a type record and a list of field entries, as constant data in flash. One interpreter in `core/src/codec.c` encodes and decodes any type from them. It is iterative, keeps an explicit nesting stack of `R2S_MAX_NEST` frames (generated: the deepest nesting among the types used), and reads descriptors through `R2S_FLASH_READ_BYTE()`.

Sizes and offsets stay `sizeof` and `offsetof` expressions over the generated structs, so one file describes every build's own structs. The tables carry `R2S_FLASH`, and the generated header carries `R2S_MAX_NEST` for the firmware build that compiles the core with the header visible.
Padding is target-specific, so the loader rejects only what its padding-blind lower bound proves over 65535 bytes; anything subtler fails the emitted per-type check at the firmware build. The generator emits one file for every build and takes no target option, so the loader cannot know any target's alignment without guessing its ABI, and a worst-case padded bound would reject configurations that still fit on low-alignment targets. The exact size is known only where the structs are compiled, so the emitted `R2S_SIZE_CHECK` per type is the rejection for the padding remainder, and its symbol names DSC-22.

**Type record (5 bytes):** `size u16` (`sizeof` of the C struct, for array strides), `first_field u16`, `field_count u8`.

**Field entry (8 bytes):**

| Field | Meaning |
| --- | --- |
| `kind u8` | BOOL, U8, I8, U16, I16, U32, I32, U64, I64, F32, F64, STR, NEST |
| `mode u8` | 0 scalar, 1 fixed array, 2 bounded array; bit 7 set when the bounded size field is `uint16_t` |
| `offset u16` | `offsetof` the field in its C struct |
| `count u16` | Array length (fixed) or bound (bounded) |
| `aux u16` | String bound for STR, type index for NEST |

The byte layout, the order of the entries, the storage of each kind and the validation a table must pass are `spec/protocol.md` section 9, which is normative. The descriptors never appear on the wire, so they can change without a protocol version bump.

## C API reference

### Public headers

```c
/* r2s.h */
#include <stdint.h>
#include "r2s/r2s_arch.h"
typedef int8_t r2s_status_t;          /* 0 ok, negative errors */
#define R2S_OK                    0
#define R2S_ERR_NOT_CONNECTED    (-1)
#define R2S_ERR_BOUNDS           (-2)
#define R2S_ERR_TX_BUSY          (-3)   /* not enough TX space; nothing was written */
#define R2S_ERR_TOPIC_REJECTED   (-4)

typedef struct { int32_t sec; uint32_t nanosec; } r2s_time_t;   /* builtin_interfaces/Time */

void r2s_init(void);
void r2s_spin_some(void);
void r2s_rx_push(uint8_t byte);           /* R2S_WITH_RX_RING only, the only ISR-safe call */
uint8_t r2s_connected(void);
r2s_time_t r2s_now(void);                               /* R2S_WITH_TIME only; {0,0} while unsynced */
uint8_t r2s_time_synced(void);                          /* R2S_WITH_TIME only */

/* R2S_WITH_LOG only; one family per level: debug, info, warn, error, fatal.
   r2s_fstr_t points to flash; use the R2S_LOG_* macros, which wrap literals. */
void r2s_log_info(r2s_fstr_t text);
void r2s_log_info_u16(r2s_fstr_t text, uint16_t v);
void r2s_log_info_i16(r2s_fstr_t text, int16_t v);
void r2s_log_info_u32(r2s_fstr_t text, uint32_t v);
void r2s_log_info_i32(r2s_fstr_t text, int32_t v);
void r2s_log_info_f32(r2s_fstr_t text, float v);
void r2s_log_info_ram(const char *text);                /* text built at runtime, in RAM */
#define R2S_LOG_INFO(lit)          r2s_log_info(R2S_FSTR(lit))
#define R2S_LOG_INFO_U16(lit, v)   r2s_log_info_u16(R2S_FSTR(lit), (v))
```

```c
/* r2s_arch.h: selected by compiler and target, overridable */
#define R2S_FLASH                  /* PROGMEM on AVR, empty elsewhere */
#define R2S_FLASH_READ_BYTE(p)     /* pgm_read_byte(p) on AVR, *(p) elsewhere */
#define R2S_FSTR(lit)              /* PSTR(lit) on AVR, (lit) elsewhere */
typedef const char *r2s_fstr_t;
```

```c
#include <stdint.h>
/* r2s_varint.h: lengths as unsigned LEB128 (spec/protocol.md, section 5).
   Not part of the firmware API: the codec uses it. The bridge reads and
   writes packed lengths with its own converter code. */
#define R2S_VARINT_MAX 0xFFFFu
#define R2S_VARINT_MAX_BYTES 3u

#define R2S_VARINT_OK 0
#define R2S_VARINT_ERR_OVERFLOW (-1)     /* VAR-2 */
#define R2S_VARINT_ERR_TRUNCATED (-2)    /* VAR-3 */
#define R2S_VARINT_ERR_NOT_SHORTEST (-3) /* VAR-4 */

uint8_t r2s_varint_encode(uint16_t value, uint8_t *out);
int8_t r2s_varint_decode(const uint8_t *data, uint16_t len, uint16_t *value, uint8_t *used);
```

```c
#include <stdint.h>
/* r2s_rcobs.h: the framing that removes every 0x00 from a frame
   (spec/protocol.md, section 4). Not part of the firmware API: the core's
   framing uses it, and so does the bridge. */
#define R2S_RCOBS_OK 0
#define R2S_RCOBS_ERR_CODE (-1)     /* COB-5 */
#define R2S_RCOBS_ERR_TRAILING (-2) /* COB-6 */

#define R2S_RCOBS_MAX_EMIT 2u

typedef struct { uint8_t run; } r2s_rcobs_encoder_t;

void r2s_rcobs_encoder_init(r2s_rcobs_encoder_t *enc);
uint8_t r2s_rcobs_encode_byte(r2s_rcobs_encoder_t *enc, uint8_t byte, uint8_t *out);
uint8_t r2s_rcobs_encode_end(r2s_rcobs_encoder_t *enc, uint8_t *out);
int8_t r2s_rcobs_decode(uint8_t *buf, uint16_t len, uint8_t **decoded, uint16_t *decoded_len);
```

### Port contract

Each port implements these as ordinary functions, resolved at link time:

```c
#include <stdint.h>
/* r2s_port.h */
uint16_t r2s_port_read(uint8_t *buf, uint16_t max);       /* non-blocking; returns bytes read (core provides it with R2S_WITH_RX_RING) */
void     r2s_port_write(const uint8_t *buf, uint16_t len); /* must accept len bytes when tx_free said so */
uint16_t r2s_port_tx_free(void);                          /* bytes writable without blocking; 0xFFFF if blocking is acceptable */
uint32_t r2s_port_tick(void);                             /* monotonic, wraps; rate = R2S_TICK_HZ; the posix port reads CLOCK_MONOTONIC */
```

The core calls `r2s_port_read` with `max = 1` while it assembles a frame, so it never consumes bytes beyond the current delimiter.

### Generated API

For each topic in the list (generator or X-macro):

<!-- snippet: skip until #75: template with <name> and <Type> placeholders, never literal C -->
```c
r2s_status_t r2s_publish_<name>(const <Type> *msg);   /* published topics */
void r2s_on_<name>(const <Type> *msg);               /* subscribed topics: prototype generated, user implements */
```

`<name>` is the topic name with `/` replaced by `_`. A topic name that cannot be mapped to a valid C identifier, or two names that map to the same identifier, is a generator error. An empty topic list is a generator error: a node with no topics has nothing to announce.

### C type mapping

| `.msg` | C |
| --- | --- |
| `bool` | `uint8_t` (0 or 1; any other value on the wire is a decode error) |
| `byte`, `char`, `uint8` | `uint8_t` |
| `int8` to `int32`, `uint16` to `uint32` | `int8_t` to `uint32_t` |
| `int64`, `uint64` | `int64_t`, `uint64_t`, copied as 8 bytes |
| `float32` | `float` |
| `float64` | `double` (32 bits on default avr-gcc, epic-cc and common PIC toolchains, where the topic is narrow) |
| `string<=N` | `char name[N + 1]`, NUL-terminated |
| `T[N]` | `T name[N]` |
| `T[<=N]` | `struct { T data[N]; uint8_t size; }` (`uint16_t size` if N > 255); the elements come first, and the count member follows at a distance rounded up to a multiple of its alignment on the build's target, which the generated header asserts at compile time |
| Nested message | Nested struct |

## Code generator specification

### Command line

```
r2s-gen generate --config r2s.yaml --out <dir> [--msg-path <dir>]... [--layout cmake|arduino|platformio]
               [--source-root <dir>] [--source-label <text>] [--hermetic]
r2s-gen bundle   --distro <name> --out <dir>                    # the Arduino library with bundled types
r2s-gen types    <pkg/msg/Type>... | --types-file <yaml> --out <dir> [--msg-path <dir>]...
                 [--bound <pkg/msg/Type.field>=<n>]... [--layout arduino|platformio|cmake]
                 [--write-config <yaml>] [--distro <name>] [--zip <file>] [--hermetic]
                                                               # a library for the user's own types
r2s-gen check    --config r2s.yaml [--msg-path <dir>]... [--hermetic]
                                                               # validate only, exit code 0 or 1
r2s-gen limits   [--distro <name>]                             # the built-in types' limits and their source
r2s-gen vectors  --type <pkg/msg/Type> --message <yaml> [--msg-path <dir>]... [--distro <name>] [--narrow] [--hermetic]
r2s-gen version

r2s-arduino library --out <dir> [--distro <name>]
r2s-arduino compile --library <dir> --fqbn <fqbn> --out <dir> <sketch>
```

### Message sources

The generator searches `--msg-path` directories first, then `share/*/msg` under `AMENT_PREFIX_PATH` when ROS is sourced, and finally the bundled snapshot of `common_interfaces` and `rcl_interfaces` for the configured distro (Apache 2.0, with attribution), so it works without ROS. When ROS is sourced and its distro differs from the configured one, the generator warns. Every resolving subcommand also takes `--hermetic`, which skips `AMENT_PREFIX_PATH` and resolves from `--msg-path` and the snapshot alone. One function builds every repository, so the flag and the search order hold in one place.

### Config schema

`r2s.yaml` is validated against a JSON Schema shipped in the package (`r2s_gen/schema/r2s.schema.json`). Keys:

| Key | Type | Required | Default |
| --- | --- | --- | --- |
| `node` | string matching `[A-Za-z][A-Za-z0-9_]*` | yes | |
| `distro` | `jazzy`, `lyrical`, `rolling` | no | `jazzy` |
| `handshake` | `full` or `compact` | no | `full` |
| `tier` | `S`, `M` or `L` (recorded in the config hash; no behaviour yet) | no | `M` |
| `features` | list of `time`, `log`, `params`, `reliable`, `rx_ring` | no | `[time, log]` |
| `topics[].name` | relative ROS topic name | yes | |
| `topics[].type` | `pkg/msg/Type` | yes | |
| `topics[].direction` | `pub` or `sub` | yes | |
| `topics[].qos` | `best_effort`, `keep_latest`, `reliable` | no | `best_effort` |
| `topics[].narrow_float64` | bool; only meaningful on 64-bit-`double` builds, forced on otherwise | no | `false` |
| `services[].name` | relative ROS service name | yes | |
| `services[].type` | `pkg/srv/Type` | yes | |
| `services[].role` | `server` or `client` | yes | |
| `actions[].name` | relative ROS action name | yes | |
| `actions[].type` | `pkg/action/Type` | yes | |
| `bounds` | map of `pkg/{msg,srv,action}/Type.field` to an int, or `[count, string_bound]` | no | |
| `limits.max_frame` | int, overrides the computed value | no | computed |

A variable-length field takes its bound from exactly one place: its `.msg` definition (`string<=12`, `T[<=N]`) or an entry in `bounds` ([message bounds](message-bounds.md) is the reader-facing page). With neither, generation fails and names the field. There is no fallback and no default, so every storage capacity in a firmware is either the definition's or a value somebody wrote down. An entry on a field the `.msg` already bounds is an error in both directions: a tighter one under-holds a message the host may legally send, and a looser one accepts a message ROS considers malformed. The bundled library is no exception: it names every field it needs in `BUNDLE_BOUNDS`, which is why its limits are somebody's choice rather than the definitions'.

Generator errors are precise and actionable: file, key or field path, what is wrong, and how to fix it. Each error message has a golden test.

### Outputs

- `r2s_generated.h` and `r2s_generated.c`: types, descriptors, topic table, publish functions, dispatch, `R2S_MAX_FRAME` with its `R2S_FRAME_NEED` floor, `R2S_MAX_NEST` and `R2S_TOPIC_COUNT`. A build flag sizing `R2S_MAX_FRAME` below the floor fails naming `R2S_FRAME_NEED`. No feature macro and no protocol version is emitted.
- A `layout`-specific wrapper (`library.properties`, `library.json` or `CMakeLists.txt`); the Arduino and PlatformIO layouts place the generated pair under `src/`, the cmake layout at the output root.
- The compact-mode `r2s_node_map.yaml` is not emitted yet: it fails with the fix to apply, and `handshake: full` is the working mode.
- Every output file starts with a header naming the generator version and config hash. A `r2s_sources.txt` manifest beside them records where each resolved type definition came from: one row per type with its kind, package and sha256 over the parsed definition, so comments and blank space never move it. The rows join the config hash, so a shadowed definition moves the banner. Output is deterministic: same inputs, byte-identical files.

### Type hash

The generator computes the REP-2011 RIHS01 hash for each type in `gen/r2s_gen/typehash.py`, from the parsed `.msg` model with only the standard library (R3: neither pip nor vendored modules are needed, since the hash input excludes defaults). A test compares the generator's hash with the one in the installed type support for every bundled type, on every supported distro.

## Bridge specification

### Executable and component

- Package `r2s_bridge`, component `r2s_bridge::Bridge`, executable `bridge`.
- One instance per serial port and up to 16 live links per process. `/dev/serial/by-id/...` paths are recommended in the docs.
- Receive framing is the core's `framer.c`, `rcobs.c` and `crc.c` compiled for the host (FRM-10). Each `FrameReader` owns a framer instance bound to its link, so several readers frame in one process; the MCU keeps the singleton on link 0.

### Parameters

Every parameter below is a read-only construction-time parameter: it is fixed
before the link opens, and a runtime set fails. An unsupported `baud` and a
malformed `rate_limit.overrides` entry both fail construction naming the
entry, the way a malformed `qos.overrides` entry already did. An override
naming no announced topic warns once per handshake.

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `port` | string | `/dev/ttyACM0` | Serial device; prefer a stable `/dev/serial/by-id/...` path, since a bare number can be reused after a USB renumbering and USB serial numbers can be spoofed |
| `baud` | int | 115200 | Baud rate; one of 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 576000, 921600, 1000000, 1152000, 1500000, 2000000, 2500000, 3000000, 3500000, 4000000 |
| `low_latency` | bool | true | Request low-latency mode on the port when supported |
| `hupcl` | bool | true | Keep the default DTR behavior (resets a Uno on open); false avoids the reset where the adapter allows it |
| `boot_wait_ms` | int | 2500 | How long to wait for an unsolicited HELLO after opening the port; at least 1 |
| `node_map` | string | empty | Declared for compact mode, unread until the loader lands |
| `expected_node_name` | string | empty | The MCU node name this bridge serves; a HELLO with another name is refused with an error and reported in /diagnostics, while an empty value allows any ([SES-47]). A changed name between handshakes rebuilds every endpoint from the new announcement's defaults ([SES-48]). USB serial numbers can be spoofed, so this checks the announced name and is not authentication |
| `reconnect_period_ms` | int | 1000 | At least 1 |
| `heartbeat_period_ms` | int | 500 | At least 1 |
| `link_timeout_ms` | int | 2000 | At least 1 |
| `max_resets_per_minute` | int | 10 | Resets per rolling minute before the re-handshake holds with exponential backoff ([SES-37]); at least 1 |
| `max_params` | int | 255 | Most parameter DECLAREs collected in one handshake ([SES-44]); 1 to 255 |
| `max_services` | int | 255 | Most service DECLAREs collected in one handshake ([SES-44]); 1 to 255 |
| `max_actions` | int | 255 | Most action DECLAREs collected in one handshake ([SES-44]); 1 to 255 |
| `max_mcu_params` | int | 255 | Most MCU parameter declares over the life of the bridge; declared dynamically typed so stale names can be undeclared, names past the cap are refused with one warning, stale non-read-only names are undeclared on the next handshake, at least 1 |
| `mcu_log.max_lines_per_sec` | int | 20 | Most MCU log lines forwarded per steady second ([LOG-6]); 0 sets no limit |
| `time_sync.enabled` | bool | true | |
| `time_sync.period_ms` | int | 5000 | Steady-state period, between 1 and 5000; refused outside |
| `rate_limit.default_hz` | double | 0 (none) | Default host-to-MCU rate limit per topic; 0 or more |
| `rate_limit.overrides` | string array | empty | Per-topic limits as `"<topic>=<hz>"`, naming the announced topic, for example `"cmd_vel=20"`; a malformed entry throws at construction |
| `tx_budget_pct` | int | 50 | Cap on host-to-MCU bandwidth, as a percentage of the link; 0 to 100 |
| `qos_depth` | int | 10 | Depth for publishers and subscriptions created for the MCU; at least 1 |
| `qos.overrides` | string array | empty | Per-topic host endpoint QoS as `"<topic>=reliable"` or `"<topic>=best_effort"`, optionally followed by `,transient_local`, naming the announced topic ([SES-31]); a malformed entry throws at construction |
| `names.allow` | string array | empty | Announced endpoints the bridge serves as `"<direction>:<name>:<type>"` with direction `pub`, `sub`, `srv`, `cli` or `act`, naming the announced direction, name and type; an empty list allows everything ([SES-42]); a malformed entry throws at construction |

The package ships these defaults as `config/r2s_bridge.params.yaml`, started
by `launch/r2s_bridge.launch.py` with `port`, `params_file`, `namespace` and `remappings` arguments.

### Published by the bridge

- `/diagnostics` (a `diagnostic_msgs/DiagnosticArray` the bridge publishes at 1 Hz from its one-shot timer, and within one poll of entering or leaving CONNECTED): link state, the steady-clock nanoseconds at which the link entered CONNECTED (`connected at`, `not available` off the link) so the handshake wait judges the transition instead of the report's arrival, whether the boot wait ran out with no unsolicited HELLO on this open (`boot wait expired`), session token and resets detected, whether a reset storm holds the re-handshake (`reset hold`) and for how long (`reset hold remaining ms`), lifetime endpoint creations (`endpoint creations`), MCU parameter totals (`mcu params`, `mcu params lifetime`, `max mcu params`, `mcu params capped`), coalesced control frames, protocol version, MCU counters from heartbeats, running MCU error report sums per code (`mcu error code 1` through `mcu error code 6`) and the per-topic breakdown (`topic <id> <name> mcu errors`), per-topic direction, verdict, sequence gaps, drops, drops while not connected and publish failures, each keyed `topic <id> <name> <key>` with `key` one of `direction`, `status`, `route`, `reliability`, `durability`, `seq gaps`, `dropped`, `not connected drops`, `publish failures` or `mcu errors`, per-service direction, verdict and route, each keyed `service <index> <name> <key>` with `key` one of `direction`, `status` or `route`, per-action verdict and route, each keyed `action <index> <name> <key>` with `key` one of `status` or `route`, time sync offset in nanoseconds, drift in ppm and round trip in nanoseconds.
- The MCU's topics, services and actions, under the names they announced and the policy below allows, after remapping and namespacing.
- MCU log messages and error reports through the bridge's logger (`<node_name>.mcu`), so they reach `/rosout`; a report names its code, topic, count since the previous report, and the field path for a bound violation. Device-supplied text is sanitised before it reaches a log or `/diagnostics` ([LOG-5]), MCU log lines are rate-limited with a suppression summary ([LOG-6]), and repeated per-frame drop warnings are throttled while every counter stays exact ([SES-46]).

### Implementation pointers

- Generic publishers and subscriptions: `rclcpp::Node::create_generic_publisher` and `create_generic_subscription`.
- Type support at runtime: `rclcpp::get_typesupport_library` and `rclcpp::get_typesupport_handle`, loading both `rosidl_typesupport_introspection_cpp` (for the field layout) and `rosidl_typesupport_cpp` (for `rmw_serialize`).
- Installed type hash: the `get_type_hash_func` member of the message type support.
- Packed to CDR: build the message in memory with the introspection `init_function`, fill it field by field, then `rmw_serialize`. CDR to packed for subscriptions: `rmw_deserialize`, then walk the fields. Conversion plans are built once per type and cached. The same walk yields the depth-first field order used by error reports.

## Test strategy

The full strategy is [the testing document](01-testing.md), which is normative. In short:

- **Test-first, from the spec down.** Behavior that crosses the wire is fixed by a conformance vector before any code; the C core, the Python reference and the bridge all run the same vectors. Every normative statement in the spec carries an ID, and CI fails when an ID has no test.
- **Designed for testability.** One static state struct per core module with a test-only reset, link-time seams (port functions, user handlers) with a scriptable fake port, time only through the port tick, pure functions for the algorithms, a thin rclcpp shell around plain C++ classes in the bridge, a functional pipeline in the generator.
- **Levels:** unit, component, contract (vectors), integration (bridge plus a posix virtual MCU), system (simavr, then hardware), plus property-based, model-based, differential, fuzz, fault-injection, golden, soak and budget tests where they fit.
- **Extent:** coverage floors per component (95% lines for the core), 100% of spec IDs and error paths, and mutation testing nightly as the real measure of test quality.
- **When:** seconds while editing, under 30 s at commit, under 20 min per PR, hours nightly, plus the hardware checklist at release.
- **Honesty:** flaky tests are bugs, tests are reviewed before the code, golden files and vectors change only on purpose, and the fakes have tests of their own.

Scenario numbers in the tickets below refer to the key end-to-end scenarios in `docs/01-testing.md`, section 10.

## CI on GitHub Actions

| Workflow | Trigger | Jobs |
| --- | --- | --- |
| `ci.yml` | Push, PR and manual | `plan` (maps the pull request's changed files to the jobs they can affect through `tools/ci_jobs.py`, which reads the Taskfile's own `sources:` lists; a shared tree, a workflow or a path no section reads selects the full matrix, and master pushes and manual runs keep it); `lint` (check_layout, ruff, mypy over `gen/r2s_gen`, check_headers, uncrustify, cppcheck, advisory clang-tidy over `bridge/` and `cpp/` with a recorded baseline, actionlint over workflows with shellcheck present, shellcheck over the composite actions' run blocks, zizmor at medium, shellcheck at warning, vectors_check, spec_coverage, zone_check, taskfile_coverage, rosdep_audit); `ament-lint` (advisory `ament_lint_common` on the ROS packages, `continue-on-error` until the cleanup tickets land); `scripts` (pytest over `scripts/` and `tools/`); `mermaid` (every mermaid block parsed with mermaid's own parser); `core` (gcc, clang, -m32; unit, vectors, sanitizers, coverage); `coverage` (head-vs-base per component: every changed line covered or excluded, and each package above its floors); `fuzz-smoke`; `gen` (the Python version pinned in `ci/versions.env`); `docs` (the drift gate over the prose, every code snippet in `README.md` and `docs/` extracted and compiled, and the built site's links); `readme` (every Getting started command runs on simavr, and the Arduino IDE custom-message walkthrough page runs its own blocks); `cpp`; `bridge-images` (CI setup: resolves the per-distro bridge images from `ci/versions.env`); `bridge` (colcon build and test in `ros:jazzy`, `ros:lyrical` and `ros:rolling`); `bridge-tsan` (the threaded bridge tests under TSan in the jazzy dev image; a pull request runs it when the plan selects `bridge`, while master pushes and manual runs keep it); `e2e-posix` (matrix: distro × `rmw_fastrtps_cpp`, `rmw_cyclonedds_cpp`, `rmw_zenoh_cpp`, with the Zenoh router started first); `e2e-avr` (matrix: one shard per leg, each running the scenario files `tests/e2e/avr-shard.sh` assigns it); `build-matrix`; `esp32` (example sketches for the ESP32 Dev Module at the pinned core); `pic-canary` (advisory, from Phase 2); `platformio` (the generated PlatformIO layout staged with the core and the port glue, built for Uno and Mega); `stm32` (STM32F103 firmware at the pinned Arm toolchain); `rp2040` (RP2040 firmware at the pinned Arm toolchain and SDK); `budgets` (size table in the job summary with base deltas, fails on breach; generated `docs/budgets.md`, fails when stale); `e2e-isolation` (two e2e sections side by side; a pull request runs them only when the plan selects `NIGHTLY`, while master pushes, manual runs and tags always run them); `nightly` (calls `nightly-jobs.yml` on schedule, on manual and master runs, and on a pull request carrying the `fuzz-long` label; the long fuzzing runs on pull requests only with that label); `isolated` (always calls `isolated-package-build.yml` on one distro, passing the plan selection for its steps to gate on, so both inner checks report and stay required); |
| `nightly.yml` | Schedule | Calls `nightly-jobs.yml` and `isolated-package-build.yml` on every pinned distro; files or comments on one `needs-triage` issue per failed job when the scheduled run fails, quoting that job's failure lines beside the run link; the e2e jobs upload their per-scenario logs on failure, named per leg |
| `nightly-jobs.yml` | Reusable | `fuzz-long` (30 min per target); `soak` (two hours per backend); `mutation` (mutation testing with a triage report); `big-endian` (core suite under qemu); `pic-sim` (the PIC18F4550 firmware in MPLAB SIM, pulling its private image from ghcr.io with the job token); `model` (the session model at 100 times the PR example count with a fresh seed, printed for replay) |
| `release.yml` | Tag | Runs `nightly-jobs.yml` (with the long legs off, including pic-sim, which needs a private image and an external package grant), the e2e isolation pairs, and the reusable `isolated-package-build.yml` once per distro on a tag first, then the release with the Arduino library zip, the Python sdist and wheel, and a `SHA256SUMS` over them attached, each asset carrying a build provenance attestation (`actions/attest-build-provenance`): only plain version tags publish, each as a full release marked Latest; a manual dispatch on a tag with dry_run=false republishes through the typed inputs context; runs lane per ref with only pull requests cancelling their older runs, and the cut keeps its own lane; the publish job needs the build and the isolated build and accepts only a tag on the release commit (last VERSION change, release subject) reachable from master, and runs in the approval-gated `release` environment on a per-run App installation token scoped to this repository; publishes nowhere else |
| `isolated-package-build.yml` | Reusable | Builds every released package from its own directory, once per distro: each package builds alone against the isolated installs before it, runs its tests and installed entry points, and fails on any path outside its copy; then a consumer project that only calls `find_package(r2s_bridge)` configures and links against the installed bridge; called from `release.yml` on a version tag so the tag run gates the publish, from `ci.yml` on one distro for pull requests touching a released package or the build scripts it uses, and from `nightly.yml` on every pinned distro |
| `cut-release.yml` | Manual and push | `prepare` (refuses a real cut without a green nightly and rehearsal on the commit unless forced, then computes the next version, updates the version files and the changelog, and opens the release pull request, or prints the version on a dry run); `docs-gate` (refuses the tag without a docs sign-off naming the release commit, then runs the link check and the example builds on that commit); `tag` (tags the signed commit once the gate passes) |
| `release-rehearsal.yml` | Schedule | Dispatches the release rehearsal on `master` (`release.yml` with `rehearsal=true`), calls `isolated-package-build.yml` on every pinned distro, and dispatches the cut dry run (`cut-release.yml` with `dry_run=true`); files or updates one `bug` `priority:high` issue naming the failed job beside the run link when the scheduled run fails, and closes it on green; never tags, publishes or opens a release pull request |
| `ci-infra-retry.yml` | Completed `ci` run | Reruns the failed jobs once when every failed job of a `master` push run, or of a run on a pull request from this repository, died of an infrastructure error (an HTTP 5xx or a refused registry pull in its log, before the tests ran); keeps the conclusion on any test failure, on a fork's run and on a branch that has moved on |
| `pin-freshness.yml` | Schedule and manual | Reviews `ci/versions.env` against upstream (`tools/pin_freshness.py`: PyPI, GitHub releases, Arduino indexes, the PlatformIO registry, Docker Hub digests, git HEADs, the OSV advisories, open Dependabot alerts) and files or updates one `needs-triage` issue; opens no pull request, so bumps still land only through the usual gates |

Rules:
- Every job runs in a pinned container image or pinned action versions. Toolchain versions (avr-gcc, arduino-cli core, ROS images, epic-cc bundle) are pinned in one file, `ci/versions.env`. A required check's image is pinned by digest as well as tag: the bridge job's per-distro images (`ROS_<distro>_IMAGE`) carry both, so an upstream rebuild cannot change that job's toolchain without a commit here. The dev image base (`ROS_IMAGE`) tracks the jazzy bridge digest, and the nightly-only bases (`UBUNTU_IMAGE`) carry a digest too; `tools/docker_pins.py` fails a tag-only FROM. Every download the images fetch is hash-verified: the CLI, Mull, RISC-V, Arm and Task tarballs against `*_SHA256` pins, and every Python package against a checked-in lock file installed with `--require-hashes`.
- A Docker Hub refusal does not stop CI, with one exception: the nightly big-endian build pulls its Ubuntu base from Docker Hub alone (#1210). Hosted runners ship with a Docker Hub login that no workflow here controls, and a rejected login fails even public pulls. `scripts/image-source.sh` probes Docker Hub before each job pulls, and names a public mirror (`mirror.gcr.io`, then Amazon ECR Public for official images) when it refuses. It accepts only a digest-pinned image, BuildKit included (`BUILDKIT_IMAGE`), and every reference it names keeps that digest, so a mirror can only serve the same bytes. The mirrors throttle shared runner addresses, so they never replace Docker Hub.
- The ROS jobs run in the official `ros:<distro>` images resolved from `ci/versions.env`, and the farm and isolated-build checks resolve dependencies through rosdep.
- Dependabot watches what it can parse (`github-actions` and `docker`, monthly grouped in `.github/dependabot.yml`); the alerts setting stays on so its findings reach the scheduled review. Nothing auto-merges a Dependabot pull request: the only automatic merge is the release cut merging its own branch, and every bump runs the usual gates.
- The `workflow_run` workflow (`ci-infra-retry.yml`) reruns a failed `master` or same-repository pull request run once when every failed job died of an infrastructure error.
- A reusable workflow's permissions are capped by its caller, and GitHub rejects the caller at startup, before any `if` runs, when a called job asks for more than the call grants. A job added to `nightly-jobs.yml` therefore comes with the same scope on all three calls (`ci.yml`, `nightly.yml`, `release.yml`), even the ones whose inputs turn it off; `scripts/test_nightly_workflow.py` fails on any shortfall.
- Every job runs on GitHub-hosted `ubuntu-24.04` runners; hardware validation stays a manual checklist tracked in #95.
- Pull request runs supersede each other; `master` runs never cancel, so every merged commit keeps its own conclusion.
- Required checks on `master`: everything in `ci.yml` except advisory jobs and jobs whose prerequisites haven't landed yet, plus `commits` and `merge-settings` (`pr-title.yml`), `newlines` and `docs-surface` (`pr-body.yml`) and `pins` (`farm.yml`); each advisory job is marked `continue-on-error` with a link to its ticket until it lands, and the `farm` matrix stays advisory by decision on #900. A matrix job's required names are its expanded ones (`bridge (jazzy)`, `scripts (0)`), and GitHub reports a job-level skip of a matrix job under the bare job name without expanding the matrix, so a matrix job gates its steps and never the job (#702). The same holds for the reusable isolated caller, which would report only the bare caller name when skipped: the call always runs and the steps inside gate on its selection, so the ruleset requires `isolated / pins` and `isolated / isolated (jazzy)`. `scripts/required-checks.sh` compares the ruleset against these names from the base commit and fails on drift.

## Research tickets

Each one ends as an issue comment whose first line starts with `Findings` and, where relevant, a proposal to change this document. Until it is done, tickets use the default.

| ID | Question | Deliverable | Default meanwhile |
| --- | --- | --- | --- |
| R1 | rosserial archaeology: features, RAM per pub/sub, time sync, reconnection, failure modes, the exact C++ API surface sketches use | Feature catalog with source links; updates to the parity table and the compatibility API | Parity table in Part I |
| R2 | Prior art: rosserial-like projects for ROS 2, micro-ROS on small parts, zenoh-pico over serial, ROS 2 hosts for the original rosserial protocol | Annotated list and a go/no-go recommendation | Proceed |
| R3 | Can `rosidl_parser` and the RIHS01 algorithm be used without a ROS install (pip), or must they be vendored | Working proof inside `gen/` with a hash test | Decided in #71: compute in `gen/r2s_gen/typehash.py` with the standard library only; no pip package, no vendored modules |
| R4 | Generic service and client APIs per supported distro | [API inventory](research/R4-generic-service-and-client-apis.md) with versions | Generic where present, introspection-based typed services elsewhere |
| R14 | Generic action server and client APIs per supported distro | API inventory with versions | Generic where present, assembled from generic services and topics or the rcl action API elsewhere |
| R5 | simavr: UART-to-pty bridging for ATmega328P/2560, tick source, EEPROM, stack painting, run in CI | `tests/harness/simavr/` running echo firmware (Uno + Mega) in CI | None needed: blocks only the e2e-avr job |
| R6 | PIC end-to-end under MPLAB SIM: UART input and output, tick (Phase 5) | `make pic-sim` feeds a frozen vector's frames at their recorded times and compares every reply; blocked until epic-cc compiles a port that reads through its buffer | Build-only PIC canary |
| R7 | CRC choice: Hamming distance of CRC-16/MCRF4XX and alternatives at our frame sizes (Koopman tables), cost on AVR | Table and recommendation | CRC-16/MCRF4XX, bitwise |
| R8 | Serial I/O in the bridge: `transport_drivers` vs asio vs termios; low-latency control on Linux; latency and DTR behavior of the 16U2, CH340 and FTDI adapters | Recommendation with latency measurements | termios behind an interface |
| R9 | XC8 builds for PIC (license terms, toolchain image), as a secondary compiler (Phase 5) | Working job or a written reason why not | epic-cc only |
| R10 | Arduino `HardwareSerial` behavior: RX buffer size per core, overflow, `availableForWrite()`, how to enlarge buffers via build flags | Notes and port recommendations | Read byte by byte in `r2s_port_read` |
| R11 | CH32V00x: which part is the tier M proof (RAM and flash of the V002, V003, V006) and its toolchain | Part choice with datasheet links | CH32V003 class, 2 KB RAM |
| R12 | Static C++ API on epic-cc for PIC14E and PIC18: verify the compile-time results in simulation, global constructors included | Simulated fixtures and an epic-cc ticket for any gap | Advisory compile-only canary |
| R13 | Mutation testing tools for C, C++ and Python (Mull, mutmut, alternatives): accuracy, speed, CI fit | Recommendation with a trial run on the core and the generator | Mull and mutmut |
| R15 | Codebase organization: review the tree and recommend (or reject) a reorganization | Findings in [the R15 research page](research/R15-codebase-organization.md) | Current layout, plus the diagram sync |

## Epics and seed tickets

Ticket IDs are for cross-reference; the ticket agent may renumber. "Deps" lists hard dependencies. Every ticket follows the template and the definition of done below.

### E00: Phase 0

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| K0 | R1 and R2 findings and the go/no-go note | | Maintainer decision recorded in the issue comment |
| K1 | Hardware spike on a real Uno: handwritten Float32 and Twist over rCOBS, minimal host script, flash and RAM measured (lives in `scratch/`, not merged) | | Measurements recorded; tier M targets confirmed or adjusted in this document |

### E10: test infrastructure

Tickets T1 to T8 are specified in `docs/01-testing.md`, section 11, with their dependencies on the epics below. T1 lands before any core ticket after C1, and T8 before any bridge ticket after H1.

### E0: repository bootstrap

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| B1 | Repository skeleton per the layout, LICENSE, README stub and `AGENTS.md` from the engineering practices draft; this document moves to `docs/00-design.md` | | Layout exists; AGENTS.md links the design document |
| B2 | CI skeleton: `ci.yml` with lint jobs and empty test jobs, `scripts/ci-test.sh` as the single suite script, pinned `ci/versions.env` | B1 | Green run on `master`; `make test` runs the same script as CI |
| B3 | Conventional commits check and git-cliff config | B1 | PR title check enforced in CI |
| B4 | Vector schema and `tools/vectors_check.py` | B1 | Invalid vector files fail CI |
| B5 | Makefile entry points + Docker dev/ci/release images + `make bootstrap`/`doctor` | B1 | Clean clone to `make test` per AGENTS.md; `dev` and `ci` identical |
| B6 | Git hooks + `make pre-pr-check` (takeoff) + `scripts/prose_check.py` + `scripts/lint-python.sh` + `scripts/push.sh` | B5 | Ritual fails a deliberately dirty PR in a test run |
| B8 | `pr-body.yml`, `cut-release.yml` | B2 | The release dry run is green |
| B7 | `tools/zone_check.py` | B2 | Fails on a deliberate function pointer and a deliberate float operation in `core/` |

### E1: specification and vectors

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| S1 | `spec/protocol.md` v0.1: frame format, CRC, rCOBS, varint, encoding rules | B1 | Matches Part I and II; reviewed by the maintainer |
| S2 | System channels, time math and state machines in the spec; confirm hash truncation and name hash | S1 | Byte tables for every opcode |
| S3 | Vectors: CRC, rCOBS, varint | B4, S1 | Includes the published check value and the rCOBS edge cases (empty, all zeros, 254 and 255 non-zero bytes) |
| S4 | Vectors: Float32, Twist (full and narrow) by hand first, then frames and a handshake transcript from the reference | S1, G4 | Hand vectors reviewed; reference reproduces them |
| S5 | P1 spec: parameters (ID 3) and the reliable channel (ID 6) | S2 | Byte tables and state machines |
| S8 | P1 spec: services and actions over the reliable channel, with a ROS 2-consistent board API | S5, R4, R14 | Byte tables and state machines; vectors for every new frame |
| S6 | Descriptor format spec (type records, field entries, validation rules) | S1 | Reviewed; used by C9 and G7 |
| S7 | Time vectors: wraparound, maximum drift, anchor expiry | S2 | Reference and C agree |

### E2: MCU core

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| C1 | Core CMake project, Unity, vector runner, coverage and sanitizer builds | B2 | `ctest` runs in CI with gcc and clang |
| C2 | CRC-16/MCRF4XX bitwise | C1, S3 | All CRC vectors pass, zero residue tested |
| C3 | rCOBS streaming encode and backward in-place decode | C1, S3 | All rCOBS vectors pass; fuzz target added |
| C4 | Varint encode and decode | C1, S3 | Vectors pass; overflow handled |
| C5 | Framer: pull through `r2s_port_read`, resync on 0x00, CRC check, limits, counters, delimiter tick | C2, C3 | Garbage and truncated input tests; a waiting frame is never overwritten; fuzz target |
| C6 | Frame transmit: `r2s_port_tx_free` check, streaming serialize, CRC and rCOBS, chunked `r2s_port_write` | C2, C3 | Frame vectors pass; TX_BUSY writes nothing |
| C7 | Optional RX ring (`R2S_WITH_RX_RING`) providing `r2s_port_read` | C1 | Single-producer, single-consumer tests including wraparound |
| C8 | MCU session: ANNOUNCING, CONNECTED, HELLO rules, TOPIC, TOPIC_STATUS, READY, heartbeat, link timeout, session token | C5, C6, S2 | Handshake transcript vectors pass |
| C9 | Codec interpreter plus handwritten descriptors and topic table for Float32 and Twist | C6, S4, S6 | Message vectors pass; nesting stack bounded |
| C10 | Posix port: pty, tick from `clock_gettime`, a test firmware with configurable topics | C8, C9 | Runs as a process the e2e tests can launch |
| C11 | Fuzz targets and seed corpora wired into `fuzz-smoke` and nightly | C5, C8, C9 | Jobs green |
| C12 | `r2s_arch.h` flash macros, flash-string logging API and `R2S_LOG_*` macros | C1 | AVR build keeps strings out of RAM (checked with avr-size) |
| C13 | Topic accessors with the flash-table backend | C8 | Unit tests; the runtime backend arrives with P11 |

### E3: generator

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| G1 | Package skeleton, CLI, `version`, packaging for pip and ament_python | B2 | `pip install` and `colcon build` both work |
| G2 | Config schema and `check` with golden error messages | G1 | Each schema rule has a failing-config test |
| G3 | Message loading from search paths and the per-distro snapshots; bounds resolution | G1 | Header, Imu, JointState resolve with bounds; unbounded without bounds is an error |
| G4 | Python reference codec, rCOBS and CRC, including narrow topics | G3, S1 | Round-trips; matches S3 vectors and the hand-made S4 vectors |
| G5 | Type hashes (RIHS01), per distro | G3, R3 | Equal to installed type support for all bundled types |
| G6 | C emission: types | G3 | Golden files; compiles with `-std=c99 -pedantic -Werror` |
| G7 | C emission: descriptors | G6, S6 | Byte-identical to C9's handwritten descriptors for Float32 and Twist; property-based round trip against G4 |
| G8 | C emission: topic table, publish functions, dispatch, limits, name collision checks | G7, C8 | Replaces C9's handwritten table in the posix test firmware |
| G9 | `vectors` subcommand | G4 | Used to produce S4 |
| G10 | Layouts: cmake and arduino | G8 | Example builds in the build matrix |
| G11 | `bundle` subcommand and the X-macro header for the Arduino library | G8, G10 | Sketch with an X-macro list builds in arduino-cli for Uno and Mega |

### E4: bridge

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| H1 | Package skeleton, component, parameters, CI in ROS containers | B2 | `colcon test` green on Jazzy and Lyrical |
| H2 | Serial transport interface; termios implementation with `hupcl` and low latency; fake transport for tests | H1, R8 | Unit tests with the fake transport |
| H3 | Link the core's framing and CRC; frame vectors pass in C++ | H1, C5, C6 | Vector tests in gtest |
| H4 | Host session state machine: boot wait, handshake, reset rules | H2, H3, S2 | Handshake transcript vectors; timeout, retry and reset tests |
| H5 | Type support loading, hash check, TOPIC_STATUS | H4 | Mismatch test rejects one topic only |
| H6 | Packed ⇄ CDR converter with cached plans and depth-first field order | H1, G4 | Byte-identical to rclcpp serialization for every vector |
| H7 | Generic publishers and subscriptions, remapping, QoS depth, keep-latest, rate limiting, bandwidth cap, round-robin | H5, H6 | Unit tests; e2e scenario 4 |
| H8 | Diagnostics | H4 | Values checked in a unit test |
| H9 | Launch file and example parameter file | H7 | Used by the e2e tests |

### E5: vertical slice end to end (Phase 1 gate)

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| V1 | `tests/e2e/` framework, posix backend, scenarios 1 to 4 | C10, H9 | Green in `e2e-posix` for all RMWs |
| V2 | Fault-injecting pty proxy and scenario 10 | V1 | Green |
| V3 | simavr harness | R5 | Echo firmware test green in CI |
| V4 | Uno + Mega firmware for the slice; e2e-avr runs scenarios 1 to 4 on both | V1, V3, G10 | Green |
| V5 | Static C++ API (`ros2serial.hpp`) over the X-macro list and the generator | G11, C13 | Uno and Mega sketches build; scenarios 1 to 4 pass with a C++ firmware |
| V6 | Arduino example sketches and a manual real-Uno + real-Mega checklist | V4, V5 | Maintainer runs both on hardware, built from the Arduino IDE |
| V7 | Runtime API with ROS 2 names (`r2s::Node`, `r2s::Publisher<T>`, `r2s::Subscription<T>`) over the RAM topic table | V5, G11 | The target sketch builds for Uno and Mega; scenarios 1 to 4 pass on the runtime path; the runtime firmware announces its topics and answers a Twist in simavr |

### E6: P0 completion, hardening and rosserial compatibility (Phase 2)

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| P1 | Logging end to end | V1, C12 | Scenario 9 |
| P2 | Time: MCU side (PONG with delimiter tick, CORRECTION, `r2s_now`) | C8, S7 | Unit tests with wraparound, drift and anchor expiry |
| P3 | Time: host estimator and scheduling | H4 | Simulated drift tests; scenario 8 |
| P4 | Reconnect and reset handling | V1 | Scenarios 6 and 7 |
| P5 | Range, Imu, JointState with bounds; error reports with field index | G8, H6 | Vectors; scenario 11 |
| P6 | Budgets: `tools/size_report.py`, `tools/stack_report.py`, `tools/budgets_table.py`, `tools/budgets.yaml`, `docs/budgets.md` | V4 | Job fails on a deliberate breach in a test PR |
| P7 | Stack painting in simavr during the e2e scenarios | V4, R5 | Measured worst case reported next to the static figure |
| P8 | Big-endian qemu job | C1 | Nightly green |
| P9 | Framing and CRC benchmark (AVR Uno/Mega): rCOBS, COBS, SLIP, rosserial style | V4, R7 | Write-up in [the framing benchmark](benchmarks/framing-crc.md) |
| P10 | Encoding benchmark (packed vs CDR vs MAVLink) | G7 | Write-up; decision on narrow per field |
| P11 | Runtime registration over RAM topic table backend: `r2s::Node`, `Publisher`, `Subscription<T>`, `connected()`, `now()`, `spin_some()`, the message types under their ROS 2 names | V5, C13 | Every e2e scenario passes on the runtime path; the posix suite runs a C++ services leg beside the C firmware |
| P12 | Link saturation and TX_BUSY | C6, V1 | Scenario 12 |
| P13 | Baud-rate matrix: 115200, 250000, 500000, 1000000 in simavr and on hardware | V4 | Results documented; default confirmed or changed |
| P14 | PIC canary job with epic-cc (advisory) | C9, V5 | Core and static C++ compile for PIC16F1938 and PIC18F4550 |
| P15 | The rosserial migration guide: the common renames, the non-mechanical rules, and a sketch before and after | P11 | Reviewed by the maintainer; the after sketch compiles in the docs snippet check |
| P16 | Protocol spec v1.0 freeze | P1 to P5, P12, S8 | Tagged; vectors frozen |

### E7: 32-bit ports and P1 (Phase 3)

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| X1 | CH32V00x port (tier M proof) | V1, R11 | Builds; budgets recorded; e2e on hardware manually |
| X2 | One small STM32 port (tier M/L) and RP2040 (tier L) | V1 | Builds; budgets recorded; e2e on hardware manually |
| X3 | ESP32, S3 and C3 built in CI via the Arduino layout | G10 | In the build matrix |
| X4 | Reliable channel | S5 | Unit and fault-injection tests |
| X5 | Parameters | X4 | `ros2 param set` reaches the MCU in e2e |
| X6 | Services | X4, R4 | Server and client e2e |
| X7 | PlatformIO layout | G10 | Install-and-build tests in CI |
| X8 | rosidl plugin wrapper | G8 | Generation from `colcon build` in a test package |
| X9 | Cross-board demo: same sketch on Uno, Mega and a 32-bit board | X1 or X2, V6 | Demo recording |
| X10a | Generator support for `.action` types | S8 | Goal, Result and Feedback emitted with ROS 2-matching hashes; golden tests |
| X10b | MCU action server with a ROS 2-consistent API | S8, X10a, X4 | S8 frames in the core and the C++ layer; unit tests and vectors; RAM per action reported |
| X10c | Bridge as the ROS 2 action server for MCU actions | S8, R14, X10a, X4, X6 | Goals reach ROS clients on every distro; disconnect and reset end goals per S8 |
| X10d | E2E scenario for actions on posix and avr | X10b, X10c | Goal, feedback and result end to end; second goal, cancel, disconnect and reset per S8 |

### E8: release (Phase 4)

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| L1 | Release workflow for every artifact | X7 | Dry-run release green |
| L2 | bloom release of the ROS packages | L1 | Packages on the buildfarm |
| L3 | Arduino Library Manager submission | L1, G11 | Library installable from the IDE |
| L4 | Docs site and the final "port your rosserial sketch" guide | P15 | Published |
| L5 | Community announcement | L2, L3, L4 | Posted on ROS Discourse |

### E9: PIC (Phase 5)

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| Y1 | epic-hal port glue: serial, tick | P14 | Builds with epic-cc for PIC16F1938 and PIC18F4550 |
| Y2 | PIC end-to-end backend under MPLAB SIM | R6, Y1 | The handshake vector replayed on the PIC backend; the harness is built and the epic-cc gap in `ci/pic-sim-baseline.txt` is the only thing between it and a green run |
| Y3 | Compact handshake (MCU, generator node map, bridge loader) | P16 | Scenarios 1 to 4 in compact mode |
| Y4 | Tier S budget proof on PIC16F1938 | Y1, Y3 | Fits tier S budgets |
| Y5 | Tier M on PIC18F2455/4550: C API and static C++ | Y1, R12 | Scenarios 1 to 4 |
| Y6 | epic-hal layout and module entry | G10, Y1 | Install-and-build test in CI |
| Y7 | PIC canary becomes a required job | Y1 | Required on `master` |
| Y8 | XC8 build (optional) | R9, Y1 | Build job or documented reason why not |
| Y9 | PIC16F877A stretch: Float32-only within one-bank buffers | Y4 | Builds and passes scenario 2, or a written reason why not |
| Y10 | Cross-board demo: the same static-API sketch on a Uno, a PIC18 and a PIC16 | Y4, Y5 | Demo recording |

## Ticket template and definition of done

```
## Context
Why this ticket exists; link to the section of the design document.

## Tests first
The tests or vectors to add before the implementation, and what each one proves.

## Acceptance criteria
- [ ] ...

## Out of scope
...

## Dependencies
Tickets that must land first.
```

A ticket is done when:

- the tests were written first and fail before the change;
- all CI jobs that apply are green;
- coverage, budgets and the zone check are not regressed;
- `spec/protocol.md` and the vectors are updated if anything on the wire changed;
- user-facing behavior is documented in `docs/` or in the public header comments;
- open questions found along the way are filed as new tickets, not left in code comments.
