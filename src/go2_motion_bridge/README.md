# go2_motion_bridge

The bridge is the only process in this workspace that should publish Go2 Sport
motion requests for Nav2/teleop. It accepts Nav2 velocity commands on
`/cmd_vel_nav`, manual velocity commands on `/cmd_vel`, and publishes Unitree
requests on `/api/sport/request`.

## Control ownership

The process starts in `autonomous` mode. Zero or noise-level `/cmd_vel`
messages do not affect Nav2 or change ownership. A message takes and latches
teleop ownership only when at least one of `linear.x`, `linear.y`, or
`angular.z` has magnitude greater than `0.02`. The first accepted velocity is
preserved across the handoff. While teleop owns control, all Nav2 commands are
ignored. A teleop zero command or command timeout stops motion and keeps teleop
ownership; there is no automatic fallback to Nav2.

Switching ownership clears the previous command and requests `StopMove` before
waiting for a fresh velocity from the new owner. To explicitly enable manual
ownership without sending a velocity first:

```bash
ros2 topic pub --once /go2_control_mode std_msgs/msg/String "{data: teleop}"
```

After teleoperation, explicitly release control. A fresh Nav2 command is then
required; cached commands are not replayed:

```bash
ros2 topic pub --once /go2_control_mode std_msgs/msg/String "{data: autonomous}"
```

`auto` and `manual` are accepted aliases. `/go2_control_mode` controls
ownership only; it is separate from `/go2_mode_cmd`, which sends robot posture
commands.

## Commands

```bash
# Nav2 velocity is normally published by Nav2; observe its isolated output.
ros2 topic echo /cmd_vel_nav

# Teleop velocity (a non-zero command above 0.02 immediately latches ownership).
ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"

# In teleop mode: immediate stop, still latched in teleop mode.
# In autonomous mode: ignored and does not affect Nav2 ownership or output.
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# Alternative explicit stop command; also acquires/latches teleop ownership.
ros2 topic pub --once /go2_mode_cmd std_msgs/msg/String "{data: stop}"

# Posture commands are accepted only while teleop owns control.
ros2 topic pub --once /go2_mode_cmd std_msgs/msg/String "{data: stand}"
ros2 topic pub --once /go2_mode_cmd std_msgs/msg/String "{data: sit}"
```

The official Go2 API mapping used here is `Move=1008`, `StopMove=1003`,
`StandUp=1004`, and `Sit=1009`. `stand_down=1005` and `damp=1001` are also
available in teleop mode. The older reference package maps `sit` to 1005, but
Unitree's API defines 1005 as `StandDown`; this bridge uses the official Go2
Sport API definition to avoid sending the wrong posture command.

## Safety and output

Start in the safe offline mode:

```bash
ros2 run go2_motion_bridge go2_motion_bridge
```

`dry_run` defaults to `true`, and `enable_motion_output` defaults to `false`.
Both gates must be explicitly overridden at startup before any Unitree request
is published. Do not do this until robot posture, Sport API connectivity,
emergency stop, speed limits, and the single-controller condition have been
verified. The node refuses to publish if the ROS graph contains multiple
`go2_motion_bridge` publishers on the request topic.

`/go2/motion_bridge/limited_cmd_vel` reports the selected, limited command.
Every Unitree request carries a unique request ID, and the bridge matches
`/api/sport/response` messages by request ID and API ID. Its five-second motion
diagnostic summarizes pure-rotation and zero-command counts, Move/StopMove
request counts, response status counts, and unanswered requests. A successful
API response confirms the API result only; it does not prove that the robot
physically moved or stopped. No automatic StandUp or motion-enable request is
sent.

Each StopMove log includes its trigger path, current mode, last Nav2 command,
last selected nonzero command, last nonzero limited command, and their ages.
The first subsequent Move log reports its delay from that stop. A Nav2 zero
Twist alone cannot distinguish goal cancellation from normal controller
stopping; correlate that event with the NavigateToPose action result.
When a nonzero selected target reverses direction, acceleration limiting can
temporarily leave the current output inside the bridge deadband. The bridge
continues publishing that limited value as Move=1008 (including a zero-valued
Move during the crossing) and records it as `slew_deadband_move`; it does not
turn this transient into StopMove=1003. StopMove remains reserved for a true
zero target, timeout, ownership/safety transition, explicit stop, or shutdown.

Velocity inputs are clamped independently by `max_linear_x`, `max_linear_y`,
and `max_angular_z`, then acceleration limited. Defaults are `0.25 m/s`,
`0.30 m/s`, and `0.60 rad/s`; `min_in_place_angular_speed` defaults to
`0.15 rad/s`. When `abs(linear.x) < 0.02` and a nonzero angular command is
below that floor, the floor is applied before the existing acceleration limit.
Commands with `linear.x >= 0.02` and zero angular commands are unchanged.
Forward, reverse, lateral, rotational, and combined arc commands are supported.
The command timeout defaults to `0.5 s` and stops motion without changing the
current owner.
