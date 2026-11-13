# cdr_tcp_bridge_server (Foxy dock)

This is a source package for the Go2 expansion dock. It subscribes to local `/livox/lidar` as `livox_ros_driver2/msg/CustomMsg`, `/livox/imu` as `sensor_msgs/msg/Imu`, and `/lowstate` as `unitree_go/msg/LowState`, retaining their raw serialized ROS CDR messages. It serves separate TCP streams: CustomMsg on 5556, IMU on 5557, and LowState on 5558. A dedicated listener on TCP/5559 receives laptop control frames and publishes the matching local ROS topics. It binds only the selected dock IP, never `0.0.0.0`.

| Direction | TCP port | Channel | Local dock topic | Type |
| --- | ---: | ---: | --- | --- |
| dock -> laptop | 5556 | 1 | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` |
| dock -> laptop | 5557 | 2 | `/livox/imu` | `sensor_msgs/msg/Imu` |
| dock -> laptop | 5558 | 3 | `/lowstate` | `unitree_go/msg/LowState` |
| laptop -> dock | 5559 | 10 | `/cmd_vel_nav` | `geometry_msgs/msg/Twist` |
| laptop -> dock | 5559 | 11 | `/cmd_vel` | `geometry_msgs/msg/Twist` |
| laptop -> dock | 5559 | 12 | `/go2_control_mode` | `std_msgs/msg/String` |
| laptop -> dock | 5559 | 13 | `/go2_mode_cmd` | `std_msgs/msg/String` |

The server only republishes these four control topics locally. It does not link Unitree SDKs, create `/api/sport/request`, start `go2_motion_bridge`, or itself command the robot.

Control safety is receiver-local: `/cmd_vel_nav` and `/cmd_vel` each have an independent `steady_clock` watchdog (`control_command_timeout_ms`, 500 ms by default). A new TCP/5559 connection, disconnect, or invalid control frame immediately publishes zero `Twist` messages to both local velocity topics and invalidates old commands. Each watchdog subsequently publishes one zero when its fresh input times out. Sender wall-clock timestamps are not used for expiry. The control listener/socket/thread is separate from all sensor streams, and malformed/non-finite `Twist` values close the control connection safely.

Before building or launching on the dock, verify that its installed `unitree_go` interfaces exactly match the laptop interfaces. `LowState` depends on all four definitions below; a same-named message with any different field, order, primitive type, or array length is incompatible with raw CDR forwarding.

```bash
source /opt/ros/foxy/setup.bash
unitree_prefix=$(ros2 pkg prefix unitree_go)
for name in LowState IMUState MotorState BmsState; do
  sha256sum "$unitree_prefix/share/unitree_go/msg/$name.msg"
done
test -f "$unitree_prefix/lib/libunitree_go__rosidl_typesupport_cpp.so"
```

Expected laptop checksums are:

```
927537585595e44ab6753741c78410f43c0fe190f3f2f47825fdb57793ed19e5  LowState.msg
95b5b2aa84fbbea748a560f18cc3950a6091c5822aa1dba326aa183327cb8198  IMUState.msg
e4c7440b1f096b723e48c626c21ef6b77d828d19af0ce5bd90e28a80590014a0  MotorState.msg
0f7ad8e09f8fd02999da9aa222ab0ecb848d9f70136af78a5ec7a10631959828  BmsState.msg
```

Do not launch this bridge if any checksum differs or the C++ typesupport library is absent. The known `ModuleNotFoundError` from Python ROS CLI only shows that the Python interface module is absent; it does not prove that DDS has no data, but this C++ bridge still requires the C++ typesupport library above.

Copy **only this source directory** to the dock, then build there:

```bash
scp -r ~/go2_real_ws/src/cdr_tcp_bridge_server USER@192.168.50.101:~/ros2_ws/src/
# on the dock
cd ~/ros2_ws
source /opt/ros/foxy/setup.bash
source ~/unitree_ros2/setup.sh
colcon build --packages-select cdr_tcp_bridge_server
source install/setup.bash
ros2 launch cdr_tcp_bridge_server server.launch.py mode:=wifi
```

For wired operation use `mode:=ethernet`. The expected dependencies are Foxy's `ament_cmake`, `rclcpp`, `rcpputils`, `ament_index_cpp`, `rosidl_runtime_cpp`, `geometry_msgs`, `std_msgs`, `livox_ros_driver2`, `unitree_go`, a C++17 compiler, and POSIX sockets. The raw generic-subscription compatibility implementation is included for Foxy. `unitree_go` must provide the matching C++ typesupport library above. Permit TCP/5556-5559 through the existing dock firewall/network policy; this package does not alter it.

This package is compiled on the laptop with Humble only. Foxy/ARM64 compilation, the actual Livox QoS, and `/lowstate` reliability must be verified on the dock before operation. `/lowstate` is configured as `RELIABLE`, matching the observed bare-DDS writer. Do not copy laptop `build/`, `install/`, or `log/` directories.

The server does not set `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY`, `CYCLONEDDS_URI`, routes, or an RMW implementation. It adds only the documented local control-topic publishers and four explicitly bound TCP listeners; it does not modify Unitree's existing DDS configuration. Whether the dock's pre-existing publishers advertise DDS over Wi-Fi is an RMW/network-policy property outside a subscriber program. Audit it before deployment with `ros2 topic info -v /livox/lidar`, `ros2 topic info -v /lowstate`, and the dock's existing CycloneDDS configuration.
