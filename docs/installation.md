# Installation

[Start here](walkthrough.md) for the complete board-to-topic walkthrough.
These instructions follow `master` and use a native Linux ROS workspace.
Docker is required for contributing to ros2serial, not for running it on a robot.

## Host packages

Use a supported ROS 2 installation: Jazzy, Lyrical, or Rolling. The walkthrough
uses Jazzy on Ubuntu 24.04. Install ROS using its
[installation instructions](https://docs.ros.org/en/jazzy/Installation.html),
including the development tools (colcon and rosdep). Initialize rosdep once
with `sudo rosdep init`, then run `rosdep update` as your user.

Clone the whole repository under your workspace's `src/`. The bridge links
the installed `r2s_core` framing library, and the generator stages firmware
from the installed `r2s_core`, `r2s_cpp` and `r2s_arduino` shares, all built
from the same checkout. Copying only `bridge/r2s_bridge` is insufficient.

```sh
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/apojomovsky/ros2serial.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to r2s_bridge r2s_gen --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg executables r2s_gen
ros2 run r2s_gen r2s-gen version
```

The generator supplies `r2s-gen` and `r2s-arduino`. The bridge executable is
`ros2 run r2s_bridge bridge`. No separate pip installation is needed.

The bridge also needs the ROS message packages your firmware uses, including
C++ introspection type support. For the first example this is `std_msgs`.

The repository is not yet distributed through the ROS apt repository
([#161](https://github.com/apojomovsky/ros2serial/issues/161)). Source installation
is the supported path here: `rosdep install` plus the colcon build above. Once
binary packages are available, one package installs the ready-to-use set and
replaces the build step; the `ros2 run` and `ros2 launch` entry points remain
the same:

```sh
sudo apt install ros-jazzy-ros2serial
```

Replace `jazzy` with your distro. The `ros2serial` umbrella package brings the
bridge node and launch files (`r2s_bridge`), the generator CLI (`r2s_gen`),
and the firmware sources the generator stages (`r2s_core`, `r2s_cpp`,
`r2s_arduino`). It leaves out the test and benchmark packages
(`r2s_bridge_tests`, `r2s_bench_nodes`), the tutorial interfaces
(`r2s_examples`, for the custom-types walkthrough), and `r2s_rosidl`, the
build-time helper for firmware packages built inside colcon.

The umbrella package does not install the Arduino side. Install
[Arduino CLI](#arduino-cli) or the IDE, the board core for your MCU, and the
Arduino library itself: the library reaches the IDE through the release ZIP
(*Sketch > Include Library > Add .ZIP Library*), not through apt. There is no
pip route for the generator alone: it ships no PyPI package, and only a
workspace or apt install gives `r2s-arduino` the firmware shares it stages.

### Compiler warnings

CMake builds warn with `-Wall -Wextra -Wpedantic` on, but warnings are not
errors by default, so a newer compiler or ROS release cannot fail a source
or farm build on a new warning. Pass `-DR2S_WERROR=ON` for the strict build
our CI uses:

```sh
colcon build --cmake-args -DR2S_WERROR=ON
```

## Arduino CLI

Install [Arduino CLI](https://arduino.github.io/arduino-cli/latest/installation/)
and make `arduino-cli` available on your PATH. Install the AVR platform:

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.6
arduino-cli board list
```

The pinned AVR core matches the project's tested toolchain. Uno and Mega use
`arduino:avr:uno` and `arduino:avr:mega`. Other boards require their own platform;
compilation support is not a promise of hardware validation.

For an ESP32, ESP32-S3 or ESP32-C3, install the `esp32` core from the
Boards Manager URL at the pinned version instead, then pick the board and
port for the cable you will use. [ESP32 boards](esp32.md) gives the URL,
the pin and the FQBN for each variant.

Prepare a library after sourcing your ROS workspace:

```sh
ros2 run r2s_gen r2s-arduino library --out ~/ros2_ws/firmware/ros2serial
```

The distro defaults to `ROS_DISTRO`; use `--distro jazzy` to choose explicitly.
Generation refuses an existing output directory, protecting edited sketches.
Keep your own sketch outside the generated library. To update, generate into a
new directory, compile against it, and flash again. A pip-only install cannot
stage a library: the firmware trees travel through the installed ROS shares,
so `r2s-arduino library` needs the sourced workspace above. Without ROS,
download the Arduino library ZIP attached to the release instead.

## Verifying a release download

Every release asset carries a build provenance attestation signed by the
release workflow, and the release attaches `SHA256SUMS` beside the assets.
Check a download against both before installing it, with the
[GitHub CLI](https://cli.github.com/) for the attestation:

```sh
sha256sum --check --ignore-missing SHA256SUMS
gh attestation verify ros2serial-arduino-<version>.zip --repo apojomovsky/ros2serial
```

The attestation names the workflow run, the tag and the commit that built the
file; `gh attestation verify` fails on a file that run did not produce. The
builds are reproducible: running
`make exec CMD='bash scripts/build-release-artifacts.sh --out dist'` from a
checkout of the release tag gives the same zip, sdist and wheel byte for byte,
because every timestamp in them comes from `SOURCE_DATE_EPOCH` and the dev
image pins the packaging tools. Another setuptools or wheel version may differ.

## Updating

Stop the bridge before flashing. Pull `master` in the source checkout, rerun
rosdep and colcon from a terminal with only the ROS underlay sourced, then source
the new workspace in a fresh terminal. Regenerate the firmware library and
recompile and upload your sketch. Mixing different protocol versions or message
definitions causes handshake rejection rather than compatible operation.

For reproducibility, record the checkout commit and Arduino platform version.
The command `ros2 run r2s_gen r2s-gen version` reports generator and wire versions.
A released checkout can be used instead, but follow the documentation shipped
with that release, which may have different tools.
