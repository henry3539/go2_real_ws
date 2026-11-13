"""Wired-only, read-only CycloneDDS environment and interface observation."""

import os
import re

from .common import CsvWriter, command_output, interface_stats, iso_time, ssh_output, unix_time


def parse_ping(output):
    loss = rtt = None
    match = re.search(r"(\d+(?:\.\d+)?)% packet loss", output)
    if match:
        loss = float(match.group(1))
    match = re.search(r"= [\d.]+/([\d.]+)/", output)
    if match:
        rtt = float(match.group(1))
    return loss, rtt


def parse_endpoint_counts(output):
    publishers = re.search(r"Publisher count:\s*(\d+)", output)
    subscribers = re.search(r"Subscription count:\s*(\d+)", output)
    return (int(publishers.group(1)) if publishers else None,
            int(subscribers.group(1)) if subscribers else None)


class DdsMonitor:
    def __init__(self, path, event_monitor, network, ssh_config):
        self.writer = CsvWriter(path, [
            "timestamp", "iso_time", "interface", "interface_up", "interface_mtu", "rx_bytes", "tx_bytes", "rx_dropped", "tx_dropped",
            "rx_errors", "tx_errors", "ping_loss_percent", "ping_avg_rtt_ms", "rmw_implementation", "ros_domain_id", "cyclonedds_uri",
            "remote_nodes", "local_graph_publishers", "local_graph_subscribers", "remote_graph_publishers", "remote_graph_subscribers",
            "remote_probe_ok", "remote_probe_error",
        ])
        self.events, self.network, self.ssh = event_monitor, network, ssh_config

    def sample(self):
        now = unix_time()
        stats = interface_stats(self.network["laptop_interface"])
        ping = command_output(["ping", "-I", self.network["laptop_interface"], "-c", "1", "-W", "1", self.network["dock_ip"]], timeout=2.0)
        loss, rtt = parse_ping(ping["stdout"])
        local_nodes = command_output(["ros2", "node", "list"], timeout=2.0)
        local_endpoints = command_output(["ros2", "topic", "info", "-v", "/livox/lidar"], timeout=2.0)
        remote = ssh_output(self.ssh["user"], self.ssh["host"],
                            "printf '%s|%s|%s\\n' \"$RMW_IMPLEMENTATION\" \"$ROS_DOMAIN_ID\" \"$CYCLONEDDS_URI\"; ros2 node list 2>/dev/null; ros2 topic info -v /livox/lidar 2>/dev/null",
                            self.ssh["timeout"])
        remote_nodes = "|".join(line for line in remote["stdout"].splitlines()[1:] if line.startswith("/"))
        local_publishers, local_subscribers = parse_endpoint_counts(local_endpoints["stdout"])
        remote_publishers, remote_subscribers = parse_endpoint_counts(remote["stdout"])
        if stats.get("operstate") != "up":
            self.events.emit("dds", "WARNING", "wired_interface_down", f"{self.network['laptop_interface']} is {stats.get('operstate', 'missing')}")
        if ping["returncode"] != 0:
            self.events.emit("dds", "WARNING", "wired_ping_failed", f"Cannot ping {self.network['dock_ip']} through {self.network['laptop_interface']}")
        env = os.environ
        self.writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "interface": self.network["laptop_interface"],
                           "interface_up": stats.get("operstate"), "interface_mtu": stats.get("mtu"), "rx_bytes": stats.get("rx_bytes"),
                           "tx_bytes": stats.get("tx_bytes"), "rx_dropped": stats.get("rx_dropped"), "tx_dropped": stats.get("tx_dropped"),
                           "rx_errors": stats.get("rx_errors"), "tx_errors": stats.get("tx_errors"), "ping_loss_percent": loss,
                           "ping_avg_rtt_ms": rtt, "rmw_implementation": env.get("RMW_IMPLEMENTATION", ""),
                           "ros_domain_id": env.get("ROS_DOMAIN_ID", "0"), "cyclonedds_uri": env.get("CYCLONEDDS_URI", ""),
                           "remote_nodes": remote_nodes, "local_graph_publishers": local_publishers, "local_graph_subscribers": local_subscribers,
                           "remote_graph_publishers": remote_publishers, "remote_graph_subscribers": remote_subscribers,
                           "remote_probe_ok": remote["returncode"] == 0, "remote_probe_error": remote["stderr"].strip()[:300]})

    def close(self):
        self.writer.close()
