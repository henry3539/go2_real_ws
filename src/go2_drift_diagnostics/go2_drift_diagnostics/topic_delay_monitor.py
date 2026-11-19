"""Runtime topic timing recorder; header age is explicitly not network latency."""

from collections import defaultdict, deque

from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

from .common import CsvWriter, iso_time, percentile, unix_time


CORE_TOPICS = ("/livox/lidar", "/livox/imu", "/Odometry", "/cloud_registered", "/cloud_registered_body")
OPTIONAL_TOPICS = ("/localization/pose", "/localization/aligned_cloud", "/localization/map_cloud")


def stamp_to_seconds(stamp):
    if stamp is None:
        return None
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def message_stamp(message):
    """CustomMsg has Header and a separate timebase; Header remains the transport-age basis."""
    header = getattr(message, "header", None)
    return stamp_to_seconds(getattr(header, "stamp", None))


def timing_flags(stamp, previous_stamp, receive, previous_receive, gap_warning_s):
    """Return interval and timestamp anomaly flags without depending on ROS message classes."""
    interval = receive - previous_receive if previous_receive is not None else None
    backwards = bool(stamp is not None and previous_stamp is not None and stamp < previous_stamp)
    duplicate = bool(stamp is not None and previous_stamp is not None and stamp == previous_stamp)
    anomalous = bool(interval is not None and interval > gap_warning_s)
    return interval, backwards, duplicate, anomalous


class TopicDelayMonitor:
    def __init__(self, node, path, event_monitor, gap_warning_s, age_warning_s, event_rate_limit_s=5.0):
        self.node, self.events = node, event_monitor
        self.gap_warning_s, self.age_warning_s = gap_warning_s, age_warning_s
        self.event_rate_limit_s = event_rate_limit_s
        self.writer = CsvWriter(path, [
            "timestamp", "iso_time", "time_basis", "header_clock_source", "topic", "message_type", "header_stamp", "header_stamp_zero",
            "receive_time", "header_age_s", "header_age_interpretation", "interval_s", "frequency_hz", "timestamp_backwards",
            "duplicate_stamp", "interval_anomaly", "callback_processing_time_s", "processing_time_basis",
            "livox_timebase_ns", "livox_point_count",
        ])
        self.stats_writer = CsvWriter(str(path).replace("topic_delay.csv", "topic_summary.csv"), [
            "timestamp", "topic", "message_type", "count", "frequency_hz", "min_interval_s", "max_interval_s",
            "p50_interval_s", "p95_interval_s", "p99_interval_s", "timestamp_backwards", "duplicate_stamps", "interval_anomalies",
            "writer_pending", "writer_dropped",
        ])
        self.subscriptions, self.types = {}, {}
        self.state = defaultdict(lambda: {"last_stamp": None, "last_receive": None, "intervals": deque(maxlen=3600),
                                           "count": 0, "backwards": 0, "duplicates": 0, "anomalies": 0})
        self._last_event = {}

    def _emit_rate_limited(self, topic, event_type, description):
        now = unix_time()
        key = (topic, event_type)
        if now - self._last_event.get(key, float("-inf")) >= self.event_rate_limit_s:
            self.events.emit("topic", "WARNING", event_type, description)
            self._last_event[key] = now

    def discover(self):
        available = {name: types for name, types in self.node.get_topic_names_and_types()}
        for topic in CORE_TOPICS + OPTIONAL_TOPICS:
            if topic not in available or topic in self.subscriptions or not available[topic]:
                continue
            message_type = available[topic][0]
            try:
                message_class = get_message(message_type)
                self.subscriptions[topic] = self.node.create_subscription(
                    message_class, topic, lambda message, t=topic, ty=message_type: self._on_message(t, ty, message),
                    qos_profile_sensor_data)
                self.types[topic] = message_type
                self.events.emit("topic", "INFO", "topic_subscribed", f"{topic} ({message_type})")
            except Exception as error:
                self.events.emit("topic", "WARNING", "topic_subscription_failed", f"{topic}: {error}")

    def _on_message(self, topic, message_type, message):
        callback_started = unix_time()
        receive = unix_time()
        stamp = message_stamp(message)
        state = self.state[topic]
        interval, backwards, duplicate, anomalous = timing_flags(
            stamp, state["last_stamp"], receive, state["last_receive"], self.gap_warning_s)
        if backwards:
            state["backwards"] += 1
            self._emit_rate_limited(topic, "timestamp_backwards", f"{topic}: ROS header stamp moved backwards")
        if anomalous:
            state["anomalies"] += 1
            self._emit_rate_limited(topic, "topic_gap", f"{topic}: {interval:.3f}s receive gap")
        if duplicate:
            state["duplicates"] += 1
            self._emit_rate_limited(topic, "duplicate_timestamp", f"{topic}: repeated ROS header stamp")
        if interval is not None:
            state["intervals"].append(interval)
        state["last_receive"], state["last_stamp"], state["count"] = receive, stamp, state["count"] + 1
        zero_stamp = stamp == 0.0 if stamp is not None else False
        header_age = receive - stamp if stamp is not None and not zero_stamp else None
        livox_timebase = getattr(message, "timebase", None)
        points = getattr(message, "points", None)
        callback_processing = unix_time() - callback_started
        self.writer.write({"timestamp": f"{receive:.6f}", "iso_time": iso_time(receive), "time_basis": "laptop_unix_realtime",
                           "header_clock_source": "ros_header_clock_unknown_origin", "topic": topic, "message_type": message_type,
                           "header_stamp": stamp, "header_stamp_zero": zero_stamp, "receive_time": receive,
                           "header_age_s": header_age, "header_age_interpretation": "receive_time_minus_header_stamp_not_network_latency",
                           "interval_s": interval,
                           "frequency_hz": 1.0 / interval if interval and interval > 0 else None,
                           "timestamp_backwards": backwards, "duplicate_stamp": duplicate, "interval_anomaly": anomalous,
                           "callback_processing_time_s": callback_processing, "processing_time_basis": "local_callback_wall_time",
                           "livox_timebase_ns": livox_timebase, "livox_point_count": len(points) if points is not None else None})
        if header_age is not None and header_age > self.age_warning_s:
            self._emit_rate_limited(topic, "header_age_high",
                                    f"{topic}: header age {header_age:.3f}s; this is not pure network delay")

    def sample(self):
        now = unix_time()
        for topic, state in self.state.items():
            values = list(state["intervals"])
            self.stats_writer.write({"timestamp": f"{now:.6f}", "topic": topic, "message_type": self.types.get(topic, ""),
                                     "count": state["count"], "frequency_hz": 1.0 / percentile(values, .5) if values and percentile(values, .5) else None,
                                     "min_interval_s": min(values) if values else None, "max_interval_s": max(values) if values else None,
                                     "p50_interval_s": percentile(values, .5), "p95_interval_s": percentile(values, .95),
                                     "p99_interval_s": percentile(values, .99), "timestamp_backwards": state["backwards"],
                                     "duplicate_stamps": state["duplicates"], "interval_anomalies": state["anomalies"],
                                     "writer_pending": self.writer.status()["pending"], "writer_dropped": self.writer.status()["dropped"]})

    def status(self):
        return {"subscriptions": len(self.subscriptions), "received_messages": sum(item["count"] for item in self.state.values()),
                "writer": self.writer.status()}

    def close(self):
        self.writer.close()
        self.stats_writer.close()
