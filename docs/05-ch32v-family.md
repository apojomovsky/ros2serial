# CH32V family as an official target

Design for #1072, on top of the research in #1071. The base layer is
decided on the ticket: the static family route builds on ch32fun,
vendored at a pinned commit, with one generated linker script per part,
and the vendor EVT kept as a register reference only. This page works
out the rest: which parts ship in which tier, the budgets, the testing,
how users consume each route, and the exact support words. It changes no
code; the implementation tickets follow once this design is approved.

All figures below come from the research comment on #1071, read on
2026-12-15. The research ticket holds the sources per figure. The
built firmware sizes in sections 1 and 3 were measured during
implementation and replace the research probe estimate.

## 1. Base layer

ch32fun is the most used base by every public count (1671 stars, about
23 commits per month over the last 12 months, committed to two days
before the research read), the only non-vendor base where the CH32V002
is first class, MIT licensed like the rest of the tree, and compatible
with the pinned toolchain (`RISCV_XPACK_VERSION=15.2.0-1` built the
footprint probe with exit 0). The research probe estimated the
startup-layer cost at 432 bytes of flash with no RAM cost against our
hand-written `start.S`. The built firmware instead measures 9764 bytes
of flash on the V003 and 9688 on the V002 against the 10240 baseline,
with RAM flat at 456 bytes. The alternatives lose on license (the WCH Arduino core ships
LGPL-2.1 core files with no top-level license file; both vendor EVTs
ship with no license file at all), on activity (2 commits per year on
each EVT), on weight (Zephyr) or on language (the Rust HAL). The vendor
EVT stays a register reference only: it is read when a bit looks wrong,
never copied, because there is no license grant to copy under.

How the tree carries ch32fun:

| Option | Shape | Verdict |
| --- | --- | --- |
| Vendored copy | `ports/ch32v/ch32fun/` holds the upstream sources plus its `LICENSE`, at the pinned commit | Recommended |
| Submodule | The tree gains a submodule pointer | Rejected: the tree keeps no submodules, and an offline checkout would not build |
| Download per build | The build fetches a tarball into the cache like the ESP32 core | Rejected: the family firmware should build from sources held in the tree, with no per-check download |

The pin lives in `ci/versions.env` beside the toolchain pins, as a
commit hash (`CH32FUN_COMMIT`), because bumping a pin is its own PR with
the size report showing the effect. A CI check diffs the vendored copy
against the upstream tree at that commit and fails on any drift, so an
edit to vendored sources is always a deliberate pin bump, never silent
bit rot. License handling: the upstream `LICENSE` file stays verbatim
in the vendored directory, our glue keeps its SPDX headers, and the
vendored paths gain a header-check exemption with that reason, the way
the vendored test sources carry theirs.

One linker script per part is generated at build time from the vendored
`ch32fun.ld` template, exactly as `ch32fun.mk` generates it, keyed by
the part (`TARGET_MCU_LD=0` for the V003, `5` for the V002, `6`/`7` for
the rest). No generated script is checked in, matching how the port
build emits the static pair at build time today. Our hand-written
`start.S`, `ch32v003.ld` and `r2s_ch32v_regs.h` retire: startup,
clock init and register definitions come from ch32fun, while the
USART1 plus SysTick port glue stays ours on top, keeping the contract
in `docs/04-porting.md` unchanged.

## 2. Which parts, in which tier

The CH32V002 stays in the supported list: the research finds it first
class in ch32fun (examples, linker entry, `CH32V002` define), with
16 KB flash and 4 KB RAM, USART1 on PD5/PD6 on the same pins as the
V003, and the same 32-bit SysTick block. The V002 gap the research
leaves is board proof, not sources: USART on ch32fun is register-direct
with no helper, so a real-board USART check on the V002 closes it
(see section 4).

| Family | Flash / RAM | ch32fun | Arduino core | EVT | Tier | Route |
| --- | --- | --- | --- | --- | --- | --- |
| V003 | 16 KB / 2 KB | Full, the primary part | Full | Native | First release | Static generated C |
| V002 | 16 KB / 4 KB | Full | Partial, no board entry | Native | First release | Static generated C |
| X035 | Larger | Full | Unknown | Native | Later | Static first, runtime objects where the core lists the part |
| V004, V005, V006, V007 | TBD (00x family) | Full | Family claimed | Native family pack | Later | Static first; V006 and V007 carry a second USART for later use |
| V10x, V20x, V30x | Larger | Full (V103, V203, V208, V303, V305, V307) | Family claimed | Native | Later | Static plus runtime objects through the Arduino core |
| CH5xx | Larger | Recent, immature | Unknown | Native | Out | None until ch32fun matures and a ticket proves the need |
| V407, V467 | Larger | Not covered | Unknown | Unknown | Out | None until a base covers them |

This design keeps the V002 and V003 in the first-release tier on the
static route only: they are the 2 KB class members of this family (the
V002 carries 4 KB, which only widens the user margin).
Larger parts take both routes where the consumable base supports them:
the static generated C route on the small parts, and the runtime
objects through the Arduino core where the part has room and the core
lists it. The Arduino core is never a route for the V002 until its
board list names the part, because partial support plus an undeclared
top-level license is not a base to ship on. CH5xx stays out because its
ch32fun support is recent; V407 and V467 stay out because no considered
base covers them. A part leaves its row only through a new ticket with
a base and a board run behind it.

## 3. Budgets

`tools/budgets.yaml` constrains each firmware above its
measured size, so a bigger jump needs a new budget. The ch32fun switch
shrank the minimal firmware instead of adding the researched 432 bytes
of flash: the built firmware measures 9764 bytes of flash on the V003
and 9688 on the V002 against the old baseline of 10240 flash and 456
RAM, judged against budgets of 12000 and 480. The first-release lines
keep generous headroom on the new base:

| Firmware key | Flash | RAM | Why |
| --- | --- | --- | --- |
| `ch32v_minimal/ch32v003/ch32v_minimal.elf` | 12000 | 480 | Measured 9764 flash with room to grow |
| `ch32v_minimal/ch32v002/ch32v_minimal.elf` | 12000 | 480 | Same firmware on the same 16 KB flash; the extra 2 KB of RAM stay with the user program |

Per-part keys replace the single `ch32v_minimal/ch32v/` key, because one
key cannot judge two memory maps. Later parts gain their lines with
their implementation tickets, measured the same way, never estimated.
How the 2 KB parts keep room for the user program: the minimal
firmware holds about 480 bytes of RAM out of 2048 on the V003 (about
3500 bytes free on the V002), the default frame limit stays where the
generator puts it for the minimal topic set, and the receive ring stays
sized to one maximum frame as the build sizes it today. A larger
`limits.max_frame` stays opt-in per firmware through `r2s.yaml`, and
the budget gate judges whatever it costs. Message storage bounds keep
their own page: [message bounds](message-bounds.md).

## 4. Testing

No emulator is planned: the research found none for these parts, and
`simavr` covers AVR only. Coverage comes from host tests with fake
registers plus real board runs, in the style of
[Real-board validation](hardware-validation.md).

| Part | CI | Board run |
| --- | --- | --- |
| V003 | Per-part build of the minimal firmware with the pinned toolchain (build only); host test of the port contract against fake registers; shared handshake conformance | Maintainer run: flash, bridge handshake, steady heartbeat, recorded verdict |
| V002 | Same three, against the 00x family headers and the V002 linker script | Maintainer run plus a USART echo check at 115200 8-N-1 over PD5/PD6, closing the register-direct gap the research leaves |
| Later families | Same three once their implementation ticket lands | Board run before the family leaves the later tier |
| Out families | Nothing | Nothing |

The host tests follow the existing `run.sh` pattern: one binary per
family register header, each behavior proved through the fake
peripherals, and the shared conformance in `ports/common/tests/`
running the boot, READY and heartbeat sequence through the core for
every new family. The V002 board check is a `needs-hardware` run: it
flashes the minimal firmware, opens the bridge on the adapter port,
expects the handshake to connect and the heartbeat to hold steady, and
records the adapter, the firmware commit and the verdict in the results
table. Board behavior the host cannot show (adapter reset, bootloader
timing, re-enumeration names) is recorded, never inferred.

## 5. How users consume it

| Tool | Path | Example | Status |
| --- | --- | --- | --- |
| Bare metal, any toolchain | `r2s.yaml` with `r2s-gen generate --layout cmake`, pinned `riscv-none-elf-gcc` | `ch32v_minimal` (exists) | First release |
| PlatformIO | `r2s-gen generate --layout platformio` with the community platform's ch32fun framework | New `ch32v_pio` example | First release, with the example landing in the implementation ticket |
| Arduino core | Runtime objects through the WCH core, where its board list names the part | Larger-part sketch | Later, never a V002 route until the core lists it |

One example per route keeps each path proven: the bare-metal example
exists today, the PlatformIO example lands with the port
implementation, and the Arduino example waits for a larger part whose
core support is full. The C and generator sides are documented in
[C and bare metal](c-and-bare-metal.md); the Arduino side follows the
[firmware guide](firmware.md) once its example exists.

## 6. Support statement

Exact words for the README, replacing the CH32V003 clause: the bridge
targets paragraph keeps its shape and gains the second part.

```text
ESP32, ESP32-S3 (UART and USB CDC) and ESP32-C3 (USB CDC)
examples and the CH32V003, CH32V002, STM32F103 and RP2040 ports are built in CI; that
does not establish real-hardware validation.
```

Exact rows for the coverage table in
[Real-board validation](hardware-validation.md): the combined CH32V003,
STM32F103 and RP2040 build-in-CI row is split so each CH32V part has
its own row:

```text
| CH32V003 | build in CI | The core and port compile for the target |
| CH32V002 | build in CI | The core and port compile for the target |
| STM32F103, RP2040 | build in CI | The core and port compile for the target |
```

Board rows in the results table stay `pending` until the maintainer runs
in section 4 pass there. The README and validation edits land with the
implementation tickets: the table rows once CI builds both parts, the
result rows once each board run passes.

## Decisions for the maintainer

1. Base handling: vendor the ch32fun sources at a pinned commit in `ci/versions.env`, with a CI drift check and the upstream license kept verbatim. Recommended: yes.
2. First release parts: V003 and V002, static generated C route only. Recommended: yes.
3. Later parts: X035, V004 through V007, V10x, V20x, V30x, static route first with runtime objects through the Arduino core where it lists the part. Recommended: yes.
4. Out parts: CH5xx, V407, V467, returning only through a new ticket with a base and a board run. Recommended: yes.
5. Budget lines: per-part keys at 12000 flash and 480 RAM for V002 and V003, later parts measured with their tickets. Recommended: yes.
6. Testing: per-part builds plus fake-register host tests and shared conformance in CI, board runs by the maintainer, no emulator. Recommended: yes.
7. Consumption: bare metal and PlatformIO in the first release with one example each, Arduino core later and never for the V002 until its board list names it. Recommended: yes.
8. Support words: the README sentence and validation rows above, applied by the implementation tickets. Recommended: yes.
