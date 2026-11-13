# Drift Diagnostics Design

The manager is one ROS node with independent monitor classes. ROS callbacks only compute and append bounded rows; slow reads (`chronyc`, `timedatectl`, `ping`, `ss`, `ros2 node list`, and password-free SSH) run through a one-thread bounded queue. Queue saturation becomes an event, not unbounded memory growth or blocked localization callbacks.

The operational modes are deliberately distinct:

| Mode | Communication evidence | Disabled module |
|---|---|---|
| `wired` | CycloneDDS environment, wired interface counters, interface-bound ping, remote read-only node query | TCP Bridge monitor |
| `wireless` | local/remote `ss -tinp`, queues, wireless interface counters, connection changes | CycloneDDS monitor |

No branch changes an environment variable, an interface, route, DDS configuration, queue size, socket buffer, localization parameter, or process lifecycle outside the bag child process it owns.

FAST-LIO is observed from `/Odometry` and registered-cloud topic timing. ICP is observed from `map -> camera_init`. Global pose is queried as `map -> body`, retaining individual odometry and ICP TF rows so a failed lookup is not silently converted into zero. The current ICP source has no quality interface; adding a read-only diagnostics topic to that package would be a future separately scoped change.
