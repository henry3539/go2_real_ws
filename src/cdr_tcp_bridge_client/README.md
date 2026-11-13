# cdr_tcp_bridge_client (Humble laptop)

Receives raw CDR from the Go2 dock and republishes `/livox/lidar` as `livox_ros_driver2/msg/CustomMsg`, `/livox/imu` as `sensor_msgs/msg/Imu`, and `/lowstate` as `unitree_go/msg/LowState` to the laptop ROS graph. It also sends the laptop's control topics to the dock over a separate reverse-direction TCP connection. It binds the configured local IPv4 address before connecting; a missing address is a fatal error, never a route fallback. LowState uses TCP/5558 and a `RELIABLE` local publisher, compatible with `go2_joint_state_bridge`'s default reliable subscription.

| Direction | TCP port | Channel | ROS topic | Type |
| --- | ---: | ---: | --- | --- |
| dock -> laptop | 5556 | 1 | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` |
| dock -> laptop | 5557 | 2 | `/livox/imu` | `sensor_msgs/msg/Imu` |
| dock -> laptop | 5558 | 3 | `/lowstate` | `unitree_go/msg/LowState` |
| laptop -> dock | 5559 | 10 | `/cmd_vel_nav` | `geometry_msgs/msg/Twist` |
| laptop -> dock | 5559 | 11 | `/cmd_vel` | `geometry_msgs/msg/Twist` |
| laptop -> dock | 5559 | 12 | `/go2_control_mode` | `std_msgs/msg/String` |
| laptop -> dock | 5559 | 13 | `/go2_mode_cmd` | `std_msgs/msg/String` |

The control path uses the existing CDR v1 payload representation and 32-byte `CDRT` frame header. TCP/5559 has a dedicated sender thread and socket, so point-cloud traffic does not queue control frames. There is one latest-only pending frame per control channel. Commands are discarded while disconnected, pending frames are cleared at reconnect, and a pending control frame older than `control_message_ttl_ms` (250 ms by default) is dropped. This client sends no motion API request and does not start `go2_motion_bridge`.

Build:

```bash
cd ~/go2_real_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cdr_tcp_bridge_client
source install/setup.bash
ros2 launch cdr_tcp_bridge_client client.launch.py mode:=wifi
```

Use `mode:=ethernet` for `192.168.123.99 -> 192.168.123.18`. Edit `config/client.yaml`, or pass `config:=/absolute/path/client.yaml`, to set a different wireless address or QoS. Do not set a different `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY`, or `CYCLONEDDS_URI` for this process than the FAST-LIO2 terminal: it publishes locally to that same graph. This package changes no network route or system configuration.

TCP/5559 must be permitted by the existing dock firewall/network policy. The client does not cache commands for later replay: commands received before the control socket connects are intentionally discarded.

See [UPSTREAM_ANALYSIS.md](UPSTREAM_ANALYSIS.md) for protocol, QoS, loss, and compatibility analysis.

For a hard laptop-side DDS boundary, launch the bridge, FAST-LIO2, RViz, and other *laptop-local* ROS processes from terminals with the identical existing domain and `ROS_LOCALHOST_ONLY=1`. Do not apply that setting or a new `ROS_DOMAIN_ID` to the dock. This ensures the client publication is available to FAST-LIO2 locally but is not advertised over Wi-Fi. If your current CycloneDDS configuration explicitly selects an interface, retain and validate that existing configuration rather than blindly unsetting or replacing it.
