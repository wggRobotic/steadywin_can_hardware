# SteadyWin CAN hardware interface

This ROS 2 `ros2_control` hardware plugin communicates with SteadyWin motors
over SocketCAN (`can0`). It supports position, velocity, and MIT control, and
publishes motor telemetry, error bitmasks, heartbeat state, and firmware
version as state interfaces.

## Source layout

| File | Responsibility |
| --- | --- |
| [`src/steadywin_hardware.cpp`](src/steadywin_hardware.cpp) | Initialization, lifecycle, torque service, and interface exports |
| [`src/can_utils.hpp`](src/can_utils.hpp), [`src/can_utils.cpp`](src/can_utils.cpp) | CAN IDs, wire encoding/decoding, and unit conversions |
| [`src/steadywin_hardware_read.cpp`](src/steadywin_hardware_read.cpp) | Telemetry, heartbeat, version, and error reads |
| [`src/steadywin_hardware_write.cpp`](src/steadywin_hardware_write.cpp) | Dispatches commands to the configured mode |
| [`src/position_control.cpp`](src/position_control.cpp), [`src/velocity_control.cpp`](src/velocity_control.cpp), [`src/mit_control.cpp`](src/mit_control.cpp) | Per-mode command encoding and sending |

## Requirements

- ROS 2 Jazzy and this package built in a colcon workspace.
- The `can0` interface configured and up at the bitrate used by the motor bus.
  The interface name is currently fixed in the driver.
- The CAN node ID configured for each joint. The example uses node ID `1`.
- A safe motor setup: secure the mechanism, keep clear of moving parts, and
  have an emergency stop available. Activating the hardware puts the motor
  into closed-loop control.

On activation, the driver first puts each axis in IDLE, reads its encoder
position and velocity, and uses those measured values to seed that mode's
setpoint before entering closed-loop control. If a valid encoder estimate is
not received within one second, activation fails and the driver attempts to
leave all axes in IDLE.

Check that SocketCAN is ready before launching:

```bash
ip -details link show can0
```

## Build and source

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select steadywin_can_hardware
source install/setup.bash
```

## Launch examples

Each launch starts the hardware, a joint-state broadcaster, and the controller
for the selected mode:

```bash
ros2 launch steadywin_can_hardware test_motor_position.launch.py
ros2 launch steadywin_can_hardware test_motor_velocity.launch.py
ros2 launch steadywin_can_hardware test_motor_mit.launch.py
```

Alternatively, use the shared launch file and select the mode explicitly:

```bash
ros2 launch steadywin_can_hardware test_motor.launch.py control_mode:=mit
```

The mode determines which command interfaces are declared in the Xacro robot
description and which controller is spawned. Do not mix command-interface
sets on a joint:

| Mode | Command interfaces | Units |
| --- | --- | --- |
| Position | `position` | Joint radians |
| Velocity | `velocity` | Joint radians/second |
| MIT | `position`, `velocity`, `effort`, `kp`, `kd` | rad, rad/s, Nm, gain, gain |

The standard position and velocity interfaces use radians and radians/second,
respectively, both for commands and state feedback. The driver converts those
values to/from the rotor revolutions used by CANSimple, accounting for the
8:1 gearbox. MIT commands already use joint-side radians and radians/second,
so they are sent without that conversion. MIT values are clamped to the
supported ranges: position
`[-12.5, 12.5]` rad, velocity `[-65, 65]` rad/s, `kp` `[0, 500]`, `kd`
`[0, 5]`, and feed-forward torque `[-50, 50]` Nm.

The example controller configurations are in
[`config/test_controllers.yaml`](config/test_controllers.yaml), and the example
joint, node ID, and mode-dependent interfaces are in
[`config/test_robot.urdf`](config/test_robot.urdf).

## Send test commands

Check that the expected controller is active and the hardware interfaces are
available:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

The following examples publish one command for the example joint:

```bash
# Position: 0.25 radians
ros2 topic pub --once /forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.25]}"

# Velocity: 0.1 radians/second
ros2 topic pub --once /forward_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.1]}"

# MIT order: [position rad, velocity rad/s, torque Nm, kp, kd]
ros2 topic pub --once /mit_forward_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 10.0, 0.5]}"
```

Use only the command corresponding to the launched mode. The MIT command array
must follow the `interface_names` order in the controller configuration.
Publishing a command can move the motor; start with conservative values and a
safe, unloaded setup.

## Read motor state

The joint state broadcaster publishes standard joint values on
`/joint_states` and additional interfaces on `/dynamic_joint_states`:

```bash
ros2 topic echo /joint_states
ros2 topic echo /dynamic_joint_states
```

Available state interfaces include:

- Standard: `position` (rad), `velocity` (rad/s), `effort` (measured torque,
  Nm).
- Telemetry: `torque_setpoint`, `iq_setpoint`, `iq_measured`, `bus_voltage`,
  `bus_current`.
- Status and errors: `axis_error`, `axis_state`, `axis_flags`, `system_error`,
  `motor_error`, `encoder_error`, `controller_error`.
- Version: `protocol_version`, `hardware_major`, `hardware_minor`,
  `hardware_revision`, `firmware_major`, `firmware_minor`, `firmware_patch`.

Error interfaces expose the raw numeric CAN bitmasks, not decoded text.
`axis_state` is the numeric state from the motor heartbeat (for example `1` is
IDLE and `8` is CLOSED_LOOP_CONTROL). Values remain zero until a response has
been received from the motor.

## Enable or disable torque

Torque is enabled when the hardware activates. To put the motor into IDLE
without deactivating telemetry, call the service:

```bash
ros2 service call /steadywin_hardware_node/set_torque_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

Re-enable it with `{data: true}`. Keep the mechanism safe when re-enabling:
the hardware seeds the command from the measured position, but the motor will
return to closed-loop control.

## Troubleshooting

- If launch reports that `can0` cannot be found or bound, bring up the correct
  SocketCAN interface and check its configured bitrate.
- If hardware initialization rejects the command interfaces, ensure the
  selected launch mode matches the mode's interface set above.
- If controller activation fails, check the selected mode and controller with
  `ros2 control list_controllers`, then verify the motor's node ID and CAN
  connection.
