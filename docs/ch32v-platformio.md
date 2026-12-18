# CH32V on PlatformIO

The `ch32v_pio` example builds the generated PlatformIO layout for both
first-release parts through the community platform's ch32fun framework.
CI builds both envs; that proves the firmware compiles for each part,
it is not a board run. [Real-board validation](hardware-validation.md)
records the level of each part, and no hardware run exists for this
route yet.

## Install the platform

Install PlatformIO Core at the pinned version, then the community
platform at the pinned commit. The pins live in `ci/versions.env` as
`PLATFORMIO_VERSION` and `PLATFORMIO_CH32V_PLATFORM_COMMIT`; the
platform keeps no releases, so the commit is the version:

```sh
pip install "platformio==6.2.0"
pio pkg install --global --platform "https://github.com/Community-PIO-CH32V/platform-ch32v.git#2d184f68ba4522e92e49b931ae763f4b9dd59f54"
```

A different Core or platform commit may compile, but it is not what CI
builds.

## Build the example

The example's `platformio.ini` names one env per part, both on
`framework = ch32fun`:

```text
[env:ch32v003]
board = genericCH32V003F4P6

[env:ch32v002]
board = genericCH32V002F4P6
```

Stage the generated pair, the core, the port glue and the ch32fun
configuration into the project, then build both envs:

```sh
r2s-gen generate --layout platformio --config examples/ch32v_pio/r2s.yaml --out lib/r2s
cp core/include/r2s/*.h lib/r2s/src/r2s/
cp core/src/*.c lib/r2s/src/ && rm lib/r2s/src/test_reset.c
cp ports/ch32v/r2s_ch32v_port.c ports/ch32v/r2s_ch32v_port.h lib/r2s/src/
cp ports/ch32v/funconfig.h src/
pio run -e ch32v003 -e ch32v002
```

`scripts/build-examples-pio.sh` runs the same staging plus the build in
CI. The ini turns the core's receive ring on and sizes it for the one
frame this config sends; the port glue feeds that ring from its USART1
interrupt.

## Flash and connect

Upload with the default protocol, then open the bridge on the adapter
port:

```sh
pio run -e ch32v003 -t upload
ros2 launch r2s_bridge r2s_bridge.launch.py port:=/dev/serial/by-id/<your-board>
```

The default `upload_protocol` is `wch-link`; `minichlink` is the
alternative. The firmware speaks on USART1 at 115200 8-N-1 and
publishes `battery` at 10 Hz once the handshake connects.

## What this route covers

Covered: the generated PlatformIO layout on ch32fun for the CH32V003
and the CH32V002, built in CI from the pinned platform. Not covered:
any board run (the levels stay at build in CI until a maintainer run
passes), the Arduino core route (which never covers the V002 until its
board list names the part), and larger CH32V parts (later tickets under
[the family design](05-ch32v-family.md)).
