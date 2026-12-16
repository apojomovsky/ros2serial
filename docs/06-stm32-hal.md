# STM32 HAL port: Blue Pill first, Black Pill second

Design for #1082, on top of the research in #1081. The research
recommends the Cube HAL as the base, byte-interrupt receive first, for
bare-metal users, with Arduino users staying on the Arduino port. This
page works out the rest: the user-facing shape, which parts ship
first, the budgets, the testing, what happens to the register port,
how each route is consumed, and the exact support words. It changes no
firmware, generator or bridge code; the implementation tickets
follow once this design is approved.

All figures below come from the research comments on #1081, read on
2026-12-15. The research holds the sources per figure. Firmware sizes
are throwaway probes, never committed; the implementation tickets
replace each estimate with a measured budget.

## 1. User-facing shape

The user owns a CubeMX generated project: clocks, pins, NVIC and
SysTick configured there. Our glue never supplies startup, a linker
script or clock code. It takes the user's UART handle and implements
the port contract from [Port to a new board](04-porting.md) on top of
it.

| Shape | Verdict |
| --- | --- |
| Glue takes the handle: `r2s_stm32_hal_init(&huart1)` starts one-byte interrupt receive, the contract read drains the core ring, write polls TXE, tick reads `HAL_GetTick` | Recommended |
| Glue owns the CubeMX configuration | Rejected: every board wiring differs and Cube regenerates the project, so our copy would rot |
| Static port with our own startup and linker, like the register port | Rejected: it duplicates the Cube project and keeps two STM32 dialects with no shared base |

The glue exposes the same four functions as every port, so the core
and the generated code do not change. Receive feeds the existing
interrupt ring: `HAL_UART_Receive_IT` takes one byte, and
`HAL_UART_RxCpltCallback` re-arms it and calls `r2s_rx_push`, exactly
like the current ISR. The tick is `HAL_GetTick` at 1 ms, matching
`R2S_TICK_HZ` 1000, so the custom SysTick goes away on this route.

Consumption is two snippets, landing with the implementation:

| Snippet | What it adds |
| --- | --- |
| CMake | Core sources, the glue file, `core/include` plus the Cube HAL and CMSIS include paths, the part define (`STM32F103xB`, `STM32F411xE`), HAL compiled outside the strict warning flags (see section 4) |
| Makefile | The same source list and flags for users outside CMake |

The snippets name the HAL driver sources per family (UART plus RCC,
GPIO, Cortex support on F1; the same set on F4) and the
`-DUSE_HAL_*_REGISTER_CALLBACKS=0U` define the research needs for the
`-Wundef` gate. DMA plus receive-to-idle stays a follow-up: the byte
path ships first, and a later ticket adds
`HAL_UARTEx_ReceiveToIdle` once the byte path is green on both
boards, with LL used only inside measured hot paths.

## 2. Which parts, in which tier

First release: Blue Pill (STM32F103C8, Cortex-M3, 64 KB flash,
20 KB RAM) and one Black Pill. Both Black Pill candidates have
PlatformIO board entries but no board entries in the Cube packs
(their Projects/ trees hold ST boards only, while the HAL drivers
cover the whole F1 and F4 families), so the CI firmware and
example builds carry their own linker and startup for the Pills.
The shipped glue is unchanged: it still takes the user's CubeMX
project, as section 1 says.

| Board | Chip | PIO board id | Verdict |
| --- | --- | --- | --- |
| Blue Pill | STM32F103C8 | `bluepill_f103c8` | First release, the tight case |
| Black Pill | STM32F411CEU6, Cortex-M4 100 MHz, 512 KB flash, 128 KB RAM | `blackpill_f411ce` | First release, recommended second board |
| Black Pill | STM32F401CCU6, Cortex-M4 84 MHz, 256 KB flash, 64 KB RAM | `blackpill_f401cc` | Compatible fallback: same F4 HAL glue, different CMSIS define and linker, added only with its own board run |
| Black Pill | STM32F401CEU6, Cortex-M4 84 MHz, 512 KB flash, 96 KB RAM | `blackpill_f401ce` | Same fallback, one row per memory map: its linker differs from the F401CC row above |

The F411CE is the recommended second board because its headroom
makes budgets uninteresting there, which keeps the first release
about proving the F103. The F401CC and F401CE share the F4
driver, so the glue covers both by construction; each still needs
its own linker and board run before it is claimed. Which Black
Pill the maintainer owns is confirmed in this ticket
(see Decisions). The F401CC and F401CE memory figures above are
per their PlatformIO board pages, read 2026-12-16.

A later family joins only through a new ticket carrying a base, a
board run and measured budgets:

| Criterion | Why |
| --- | --- |
| Cube HAL pack under a BSD-3-Clause style licence, fetchable at a pinned tag | Keeps the licensing boundary in AGENTS.md and the pin-per-PR rule |
| Pinned fetch demonstrated in CI, no vendoring | Cube packs are large; the tree holds no third-party silicon sources |
| Measured budget lines from the built firmware | Estimates never judge a part |
| Host stub test plus CI build plus maintainer board run | Same three legs as every port (see section 4) |

## 3. Budgets

`tools/budgets.yaml` constrains each firmware above its measured
size. The research probes (pinned xPack ARM GCC, `-Os`,
nano/nosys, `--gc-sections`) put the HAL cost of the full
firmware at +3990 flash and +91 RAM on the F103 against the
register port (11573 flash and 536 RAM against 7583 and 445),
about 18 percent of the Blue Pill flash. The Black Pill only has
a minimal-UART probe (5616 flash, 92 RAM on F401); no
full-firmware figure exists there, so no F4 line is set here.

| Firmware key | Flash | RAM | Why |
| --- | --- | --- | --- |
| `stm32/firmware.elf` | 8700 | 470 | Unchanged: the register port keeps its line |
| `stm32_hal/f103/firmware.elf` | 14000 | 650 | About a fifth above the research probe; the implementation ticket sets the exact line from the measured build |
| `stm32_hal/f411/firmware.elf` | measured | measured | Set by the F411 implementation ticket from its build, never estimated here |

Per-part keys replace any single HAL key, because one key cannot
judge two memory maps, the same reason the CH32V lines are
per-part. The F103 is the tight case: the register line stays as
the dependency-free floor, and the HAL line shows what Cube
convenience costs. Stack reads `n/a` on these rows, as on the
existing STM32 row; the HAL dispatch nests one ISR deeper than
the direct ISR, and the implementation ticket records whether
that needs a stack line. Message storage bounds keep their own
page: [message bounds](message-bounds.md).

## 4. Testing

No emulator is planned: `simavr` covers AVR only. Coverage comes
from host tests with a stubbed HAL header, a CI build against a
pinned fetched Cube package, and a real board run by the
maintainer, in the style of [Real-board
validation](hardware-validation.md).

| Part | CI | Board run |
| --- | --- | --- |
| F103 HAL | Build of the minimal firmware at the pinned toolchain against the fetched F1 pack (tag v1.8.7); host test of the port contract against stubbed HAL types plus the shared handshake conformance | Maintainer run: flash, bridge handshake, steady heartbeat, recorded verdict |
| F411 HAL | Same three, against the fetched F4 pack (tag v1.29.0) and the F411 linker | Maintainer run on the confirmed Black Pill chip, same report |
| Later families | Same three once their ticket lands | Board run before the family is claimed |

The host test follows the existing `run.sh` pattern: stub
`UART_HandleTypeDef` and the HAL calls used (init, transmit,
one-byte receive, tick) behind a host-test flag in the style of
the register port's `R2S_STM32_HOST_TEST`, prime RX bytes
through the stubbed callback, and read back the order bytes left
the capture buffer in, with state reset before each check. The shared conformance in `ports/common/tests/` runs
the boot, READY and heartbeat sequence through the core for the
new glue, as for every port.

The Cube fetch is a pinned `git clone --depth 1 --branch vX.Y.Z`
plus the HAL driver and CMSIS device submodules, verified in the
research; the pins live in `ci/versions.env` beside the toolchain
pins, because bumping a pin is its own pull request with the size
report showing the effect. PlatformIO is not the CI fetch route:
its framework packages lag the packs and keep few versions, so a
pin there can rot. Two warnings-scope notes the research
proved: HAL headers trip the `-Wundef` gate without the register
callbacks define, and HAL sources trip `-Wconversion`, so the HAL
compiles outside the strict warning flags like other
third-party code. DMA handles carry function pointers; that is
port-side code, outside the `core/` zone check.

## 5. The register port beside it

The existing F103 register port stays. It is the dependency-free
minimal route: no vendor code, 7583 flash against 11573 for the
HAL probe, and it already builds in CI with a host test.

| Option | Verdict |
| --- | --- |
| Replace now | Rejected: the HAL cost is a probe, not a CI measurement, and no board has run it |
| Keep forever | Rejected: two STM32 dialects cost review and doc attention on every port change |
| Keep until the HAL proves itself, then decide | Recommended |

The retirement condition is explicit: after the HAL F103 firmware
meets its budget in CI and a Blue Pill board run passes on the
HAL glue, a follow-up ticket moves new users to the HAL route and
decides whether the register port retires or stays as the minimal
route. Until then both build, both test, and both share the core
and the conformance suite, which bounds the cost of the pair.

## 6. How users consume it

| Tool | Path | Status |
| --- | --- | --- |
| CubeMX project, any toolchain | Add the glue plus the section 1 snippet to the generated project; `r2s-gen generate --layout cmake` for the pair | First release |
| PlatformIO | `r2s-gen generate --layout platformio` with the `ststm32` platform and the `stm32cube` framework, one env per board | First release, with the example landing in the implementation ticket |
| Arduino core | Runtime objects through the STM32duino core, where its board list names the part | Later, through the Arduino port, never through this glue |

One example per route keeps each path proven: the CubeMX snippet
is exercised by the CI firmware builds, and the PlatformIO
example lands with the port implementation, mirroring the CH32V
`ch32v_pio` example. The Arduino core already reaches all three
candidate chips, so Arduino IDE and PlatformIO-Arduino users are
covered without a HAL port; adding STM32 rows to
`ports/arduino/boards.list` is its own ticket and this design
adds none. The C and generator sides are documented in [C and
bare metal](c-and-bare-metal.md).

## 7. Support statement

Exact words for the README, replacing the STM32 clause once the
implementation tickets land:

```text
examples and the CH32V003, CH32V002, STM32F103, STM32F103-HAL, STM32F411-HAL
and RP2040 ports are built in CI; that
does not establish real-hardware validation.
```

Exact rows for the coverage table in [Real-board
validation](hardware-validation.md): the combined STM32F103 and
RP2040 build-in-CI row is split so each STM32 route has its own
row:

```text
| STM32F103 (register) | build in CI | The core and port compile for the target |
| STM32F103 (HAL) | build in CI | The core and glue compile against the fetched Cube F1 pack |
| STM32F411 (HAL) | build in CI | The core and glue compile against the fetched Cube F4 pack |
| RP2040 | build in CI | The core and port compile for the target |
```

Board rows in the results table stay `pending` until the
maintainer runs in section 4 pass there. The README and
validation edits land with the implementation tickets: the table
rows once CI builds each route, the result rows once each board
run passes.

## Decisions for the maintainer

1. User shape: glue taking the user's UART handle with CMake and Makefile snippets, no startup, linker or clock code from us. Recommended: yes.
2. Second board: Black Pill F411CE, with the F401CC as a compatible fallback needing only its linker and board run; confirm which Black Pill hardware is available for the board runs. Recommended: F411CE.
3. Family criteria: BSD-style Cube licence, pinned tag fetch, measured budgets, and the three test legs before any later family is claimed. Recommended: yes.
4. Budget lines: keep `stm32/firmware.elf`, add per-part `stm32_hal` keys at about a fifth above measured, F103 estimated here and fixed by its implementation, F411 set only from its measured build. Recommended: yes.
5. Testing: stubbed-HAL host test plus shared conformance, CI build against the pinned fetched packs (F1 v1.8.7, F4 v1.29.0 in `ci/versions.env`), board runs by the maintainer, no emulator. Recommended: yes.
6. Register port: keep beside the HAL port until HAL F103 meets its budget and passes a Blue Pill board run, then a follow-up ticket decides retirement. Recommended: yes.
7. Consumption: CubeMX plus PlatformIO (`ststm32` with the `stm32cube` framework) in the first release with one example each, Arduino core later through the Arduino port only. Recommended: yes.
8. Support words: the README sentence and validation rows above, applied by the implementation tickets. Recommended: yes.
