"""Read-only motion commands and optional Nav2 action-status observations."""

from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .common import CsvWriter, iso_time, unix_time


TWIST_TOPICS = ("/cmd_vel", "/go2/motion_bridge/limited_cmd_vel")
NAVIGATION_STATUS_TOPIC = "/navigate_to_pose/_action/status"
STATUS_NAMES = {0: "unknown", 1: "accepted", 2: "executing", 3: "canceling", 4: "succeeded", 5: "canceled", 6: "aborted"}


class MotionMonitor:
    def __init__(self, node, directory, event_monitor):
        self.node, self.events = node, event_monitor
        self.writer = CsvWriter(directory / "motion_commands.csv", [
            "timestamp", "iso_time", "time_basis", "topic", "receive_time", "linear_x", "linear_y", "linear_z",
            "angular_x", "angular_y", "angular_z", "message_count",
        ])
        self.navigation_writer = CsvWriter(directory / "navigation_status.csv", [
            "timestamp", "iso_time", "time_basis", "topic", "goal_id", "status", "status_name", "changed",
        ])
        self.subscriptions = {}
        self.latest = {}
        self.counts = {topic: 0 for topic in TWIST_TOPICS}
        self._last_navigation = {}

    def discover(self, available):
        for topic in TWIST_TOPICS:
            if topic not in available or topic in self.subscriptions:
                continue
            if "geometry_msgs/msg/Twist" not in available[topic]:
                self.events.emit("motion", "WARNING", "motion_topic_type_unsupported", f"{topic}: {available[topic]}")
                continue
            self.subscriptions[topic] = self.node.create_subscription(
                Twist, topic, lambda message, name=topic: self._on_twist(name, message), 10)
            self.events.emit("motion", "INFO", "motion_topic_subscribed", topic)
        if NAVIGATION_STATUS_TOPIC in available and NAVIGATION_STATUS_TOPIC not in self.subscriptions:
            if "action_msgs/msg/GoalStatusArray" in available[NAVIGATION_STATUS_TOPIC]:
                from action_msgs.msg import GoalStatusArray
                qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
                self.subscriptions[NAVIGATION_STATUS_TOPIC] = self.node.create_subscription(
                    GoalStatusArray, NAVIGATION_STATUS_TOPIC, self._on_navigation_status, qos)
                self.events.emit("navigation", "INFO", "navigation_status_subscribed", NAVIGATION_STATUS_TOPIC)

    def _on_twist(self, topic, message):
        now = unix_time()
        self.counts[topic] += 1
        values = (message.linear.x, message.linear.y, message.linear.z,
                  message.angular.x, message.angular.y, message.angular.z)
        self.latest[topic] = {"receive_time": now, "linear_speed_mps": sum(value * value for value in values[:3]) ** .5,
                              "angular_speed_radps": sum(value * value for value in values[3:]) ** .5, "values": values}
        self.writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "time_basis": "laptop_unix_realtime",
                           "topic": topic, "receive_time": now, "linear_x": values[0], "linear_y": values[1], "linear_z": values[2],
                           "angular_x": values[3], "angular_y": values[4], "angular_z": values[5], "message_count": self.counts[topic]})

    def _on_navigation_status(self, message):
        now = unix_time()
        for status in message.status_list:
            goal_id = bytes(status.goal_info.goal_id.uuid).hex()
            changed = self._last_navigation.get(goal_id) != status.status
            self._last_navigation[goal_id] = status.status
            self.navigation_writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "time_basis": "laptop_unix_realtime",
                                          "topic": NAVIGATION_STATUS_TOPIC, "goal_id": goal_id, "status": status.status,
                                          "status_name": STATUS_NAMES.get(status.status, "unknown"), "changed": changed})
            if changed:
                self.events.emit("navigation", "INFO", "navigation_goal_status", f"{goal_id}: {STATUS_NAMES.get(status.status, 'unknown')}")

    def latest_motion(self):
        return {topic: self.latest.get(topic) for topic in TWIST_TOPICS}

    def status(self):
        return {"received_messages": sum(self.counts.values()), "counts": dict(self.counts), "writer": self.writer.status()}

    def close(self):
        self.writer.close()
        self.navigation_writer.close()
