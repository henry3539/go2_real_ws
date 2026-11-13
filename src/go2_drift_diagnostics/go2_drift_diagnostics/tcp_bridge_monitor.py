"""Wireless TCP CDR Bridge health sampling without changing socket state."""

import re

from .common import CsvWriter, command_output, interface_stats, iso_time, ssh_output, unix_time


def parse_ss(text, ports):
    rows = []
    for line in text.splitlines():
        if not any(re.search(rf"[:.]({port})(?:\s|$)", line) for port in ports):
            continue
        fields = line.split()
        if len(fields) < 5 or fields[0] not in ("ESTAB", "LISTEN", "CLOSE-WAIT", "SYN-SENT", "SYN-RECV"):
            continue
        rows.append({"state": fields[0], "recv_q": fields[1], "send_q": fields[2], "local": fields[3], "peer": fields[4], "detail": line[:800]})
    return rows


class TcpBridgeMonitor:
    def __init__(self, path, event_monitor, network, ssh_config, ports):
        self.writer = CsvWriter(path, ["timestamp", "iso_time", "side", "port", "state", "recv_q", "send_q", "local_endpoint", "peer_endpoint",
                                       "interface", "rx_bytes", "tx_bytes", "rx_dropped", "tx_dropped", "connection_count", "ss_detail", "probe_error"])
        self.events, self.network, self.ssh, self.ports = event_monitor, network, ssh_config, [int(port) for port in ports]
        self.previous_connections = {"local": 0, "remote": 0}

    def _write_side(self, now, side, text, error, stats=None):
        rows = parse_ss(text, self.ports)
        if len(rows) != self.previous_connections[side]:
            self.events.emit("tcp_bridge", "WARNING" if self.previous_connections[side] else "INFO", "tcp_connection_change",
                             f"{side}: bridge TCP connection count {self.previous_connections[side]} -> {len(rows)}")
        self.previous_connections[side] = len(rows)
        if not rows:
            rows = [{"state": "absent", "recv_q": None, "send_q": None, "local": "", "peer": "", "detail": ""}]
        for entry in rows:
            port_match = re.search(r":(555[678])", entry["local"] + " " + entry["peer"])
            send_queue = int(entry["send_q"]) if str(entry["send_q"]).isdigit() else None
            if send_queue and send_queue > 0:
                self.events.emit("tcp_bridge", "WARNING", "tcp_send_queue_nonzero", f"{side} {entry['local']} send queue {send_queue}")
            self.writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now), "side": side,
                               "port": port_match.group(1) if port_match else "", "state": entry["state"], "recv_q": entry["recv_q"],
                               "send_q": entry["send_q"], "local_endpoint": entry["local"], "peer_endpoint": entry["peer"],
                               "interface": self.network["laptop_interface"] if side == "local" else self.network["dock_interface"],
                               "rx_bytes": stats.get("rx_bytes") if stats else "", "tx_bytes": stats.get("tx_bytes") if stats else "",
                               "rx_dropped": stats.get("rx_dropped") if stats else "", "tx_dropped": stats.get("tx_dropped") if stats else "",
                               "connection_count": len(parse_ss(text, self.ports)), "ss_detail": entry["detail"], "probe_error": error[:300]})

    def sample(self):
        now = unix_time()
        local = command_output(["ss", "-tinp"], timeout=2.0)
        self._write_side(now, "local", local["stdout"], local["stderr"], interface_stats(self.network["laptop_interface"]))
        remote = ssh_output(self.ssh["user"], self.ssh["host"], "ss -tinp 2>/dev/null", self.ssh["timeout"])
        self._write_side(now, "remote", remote["stdout"], remote["stderr"])

    def close(self):
        self.writer.close()
