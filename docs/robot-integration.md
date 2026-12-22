# Launch ros2serial with your robot

After the [first connection](walkthrough.md), place the bridge in your robot's
bringup package. Keep firmware topic names relative and configure placement on
the host, so one sketch can serve different robots without reflashing.

## Launch and run

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py \
  port:=/dev/ttyACM0 namespace:=panel remappings:='button:=pressed,led:=indicator'
```

This exposes `/panel/pressed` and `/panel/indicator`. The node is
`/panel/r2s_bridge`. To run the executable directly:

```sh
ros2 run r2s_bridge bridge --ros-args \
  -p port:=/dev/ttyACM0 -p baud:=115200 -r __ns:=/panel -r button:=pressed
```

Use `/dev/serial/by-id/...` when your USB adapter provides a stable identity.
Find it with `ls -l /dev/serial/by-id/`; use that path for upload and launch.
Identical adapters without unique serial numbers may need a local udev rule.
USB serial numbers can be spoofed, so set the bridge's `expected_node_name`
to check which board answers.

## Include from a launch file

Install this as a launch file in your robot's bringup package, and declare
`r2s_bridge` as an `exec_depend` in its `package.xml`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('panel_port', default_value='/dev/ttyACM0'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('r2s_bridge'),
                            'launch',
                            'r2s_bridge.launch.py',
                        ]
                    )
                ),
                launch_arguments={
                    'port': LaunchConfiguration('panel_port'),
                    'namespace': 'panel',
                    'remappings': 'button:=pressed,led:=indicator',
                }.items(),
            ),
        ]
    )
```

For two boards, include the bridge launch file twice with distinct ports and
namespaces. Each inclusion starts one bridge process. A component-based setup
can instead load `r2s_bridge::Bridge` instances into a component container; each
instance still owns one serial port. Never open the same port twice.

## Component containers

Every entity of a bridge instance lives on the node's default mutually
exclusive callback group, so one instance is safe in any standard container:
single-threaded (`component_container`), multi-threaded
(`component_container_mt`) and isolated (`component_container_isolated`).
A multi-threaded container runs at most one bridge callback at a time per
instance; several instances in one container keep separate links, since
each instance owns its serial port, its router and its session.

## Endpoint names

Announce relative topic, service and action names in firmware, such as
`button` and `led`, and place them from the host: the bridge resolves every
announced name under its own namespace, so one sketch serves different
robots without reflashing. A name starting with `/` is refused with the
endpoint kind's STATUS verdict and an error log telling you to announce a
relative name and use a ROS remapping instead; there is no setting that
allows absolute names. A name starting with `~/` stays allowed, since it
resolves under the node's own namespace.

To expose a firmware endpoint in another namespace, remap it. With a sketch
announcing `button`, this inclusion exposes `/estop` beside the namespaced
node, instead of `/panel/button`:

```python
IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        PathJoinSubstitution(
            [
                FindPackageShare('r2s_bridge'),
                'launch',
                'r2s_bridge.launch.py',
            ]
        )
    ),
    launch_arguments={
        'port': '/dev/ttyACM0',
        'namespace': 'panel',
        'remappings': 'button:=/estop',
    }.items(),
)
```

The same from the command line:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py \
  port:=/dev/ttyACM0 namespace:=panel remappings:='button:=/estop'
```

The bridge node is `/panel/r2s_bridge`, and its `button` topic is remapped
to `/estop`. The launch remapping renames the announced name, so rate
limits, QoS overrides and the allow list below keep naming `button`.

Some names are never served. The bridge refuses an announced name reserved
for the ROS graph, for every endpoint kind and direction: `rosout`,
`diagnostics`, `parameter_events`, the node parameter service names
(`describe_parameters`, `get_parameter_types`, `get_parameters`,
`list_parameters`, `set_parameters`, `set_parameters_atomically`) and the
node logging service names (`get_loggers`, `set_logger_levels`). Its own
`/diagnostics` topic is created at startup and never depends on an
announced name.

The optional `names.allow` parameter restricts endpoints by direction,
name and type. Each entry is `<direction>:<name>:<type>` with direction
`pub`, `sub`, `srv`, `cli` or `act`, for example
`names.allow: ["pub:button:std_msgs/msg/Bool"]`. An empty list, the
default, allows everything; any other announced endpoint is refused. Every
refused name appears in `/diagnostics` with its verdict.

## Configuration

The launch file accepts `port`, `params_file`, `namespace`, `remappings`,
`log_level`, and `mcu_log_level`. Inspect them with:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py --show-args
```

`baud` is a node parameter, not a launch argument. Put it in a parameter file
or pass it to `ros2 run` as above. Match the firmware's `node.begin()` baud.
For a namespaced node, use a wildcard or the fully qualified node name in YAML:

```yaml
/**:
  ros__parameters:
    baud: 115200
    boot_wait_ms: 2500
    rate_limit.default_hz: 20.0
    rate_limit.overrides: ["led=10"]
    tx_budget_pct: 50
    qos_depth: 10
    qos.overrides: ["battery=reliable"]
```

Save this as `panel.yaml`, then launch:

```sh
ros2 launch r2s_bridge r2s_bridge.launch.py \
  port:=/dev/ttyACM0 namespace:=panel params_file:=/absolute/path/to/panel.yaml
```

Rate limits apply to host-to-MCU traffic and name firmware topics before
remapping. They do not throttle the MCU's publishers; set those rates in the
sketch. Omitted values use the node defaults. Startup configuration is not a
promise that a parameter can be changed while the link runs.

## Observe the link

```sh
ros2 node info /panel/r2s_bridge
ros2 topic info /panel/pressed --verbose
ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once
```

Diagnostics report link state, topic acceptance, drops, and time synchronization.
MCU logs appear under the bridge's `.mcu` logger and in `/rosout` once the firmware
is built with `R2S_WITH_LOG`. Enable bridge
logging with `log_level:=debug` when diagnosing connection problems.
MCU topics are best effort unless the MCU announces the reliable flag, and
the bridge creates its host endpoint with that reliability. A best-effort
publisher does not match a reliable subscriber: a default `rclcpp`
subscriber asks for reliable, so it receives nothing from a best-effort
MCU topic. Subscribe with `rclcpp::SensorDataQoS()` on the subscriber
side, or set the bridge override `qos.overrides: ["battery=reliable"]`
to make the host publisher reliable. Check the matched endpoints with
`ros2 topic info /battery --verbose`, which shows each endpoint's
reliability. The override changes only the host endpoint; nothing on
the serial wire changes, and serial delivery stays best effort in
substance.
