from .common import CsvWriter, iso_time, unix_time


class EventMonitor:
    def __init__(self, path, started_at):
        self.started_at = started_at
        self.writer = CsvWriter(path, ["timestamp", "iso_time", "elapsed_time", "module", "severity", "event_type", "description"])

    def emit(self, module, severity, event_type, description):
        now = unix_time()
        self.writer.write({"timestamp": f"{now:.6f}", "iso_time": iso_time(now),
                           "elapsed_time": f"{now - self.started_at:.3f}", "module": module,
                           "severity": severity, "event_type": event_type, "description": description})

    def close(self):
        self.writer.close()
