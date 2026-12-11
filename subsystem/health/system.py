"""Linux CPU load, memory and network use, read from ``/proc``."""

import os

import telemetry
import wpilib

# Network interface used for DS/radio comms on the controller
NET_IFACE = "eth0"


class SystemBlock:
    """Logs Linux metrics to ``Health/System``; each part is skipped quietly where ``/proc`` is missing (sim, Windows, macOS).

    Values: ``cpuPercent``, ``loadAvg1m``, ``loadAvg5m``, ``loadAvg15m``,
    ``memTotalMB``, ``memUsedMB``, ``memFreeMB``, ``memPercent``, and under
    ``network``: ``rxPackets``, ``txPackets``, ``rxErrors``, ``txErrors``,
    ``rxDropped``, ``txDropped``, ``rxKbps``, ``txKbps``.
    """

    def __init__(self) -> None:
        self._table = telemetry.get_table("Health/System")
        self._net = self._table.get_table("network")
        # State for the CPU % calculation between calls
        self._prev_cpu_idle = 0
        self._prev_cpu_total = 0
        # State for the bandwidth calculation between calls
        self._prev_net_rx_bytes = 0
        self._prev_net_tx_bytes = 0
        self._prev_net_time = wpilib.Timer.get_timestamp()

    def update(self) -> None:
        """Read and log CPU, memory and network use once."""
        self._log_cpu()
        self._log_memory()
        self._log_network()

    def _log_cpu(self) -> None:
        try:
            load1, load5, load15 = os.getloadavg()
        except (OSError, AttributeError):
            return  # no load averages on this platform
        self._table.log("loadAvg1m", load1)
        self._table.log("loadAvg5m", load5)
        self._table.log("loadAvg15m", load15)
        try:
            with open("/proc/stat") as f:
                fields = f.readline().split()
        except OSError:
            return  # /proc/stat not available: expected off the robot
        # fields: cpu user nice system idle iowait irq softirq steal guest guest_nice
        vals = [int(x) for x in fields[1:]]
        idle, total = vals[3], sum(vals)
        d_idle, d_total = idle - self._prev_cpu_idle, total - self._prev_cpu_total
        if d_total > 0:
            self._table.log("cpuPercent", 100.0 * (1.0 - d_idle / d_total))
        self._prev_cpu_idle, self._prev_cpu_total = idle, total

    def _log_memory(self) -> None:
        try:
            mem = {}
            with open("/proc/meminfo") as f:
                for line in f:
                    key, val = line.split(":", 1)
                    mem[key.strip()] = int(val.split()[0])  # kB
        except OSError:
            return  # /proc/meminfo not available: expected off the robot
        total_mb = mem.get("MemTotal", 0) / 1024.0
        avail_mb = mem.get("MemAvailable", 0) / 1024.0
        used_mb = total_mb - avail_mb
        self._table.log("memTotalMB", total_mb)
        self._table.log("memUsedMB", used_mb)
        self._table.log("memFreeMB", avail_mb)
        if total_mb > 0:
            self._table.log("memPercent", 100.0 * used_mb / total_mb)

    def _log_network(self) -> None:
        try:
            with open("/proc/net/dev") as f:
                lines = f.readlines()
        except OSError:
            return  # /proc/net/dev not available: expected off the robot
        for line in lines:
            if NET_IFACE + ":" not in line:
                continue
            # columns after the interface name:
            # rx: bytes packets errs drop fifo frame compressed multicast
            # tx: bytes packets errs drop fifo colls carrier compressed
            parts = line.split()
            rx_bytes, tx_bytes = int(parts[1]), int(parts[9])
            self._net.log("rxPackets", int(parts[2]))
            self._net.log("rxErrors", int(parts[3]))
            self._net.log("rxDropped", int(parts[4]))
            self._net.log("txPackets", int(parts[10]))
            self._net.log("txErrors", int(parts[11]))
            self._net.log("txDropped", int(parts[12]))
            now = wpilib.Timer.get_timestamp()
            dt = now - self._prev_net_time
            if dt > 0 and self._prev_net_rx_bytes > 0:
                self._net.log("rxKbps", (rx_bytes - self._prev_net_rx_bytes) / dt / 1024.0)
                self._net.log("txKbps", (tx_bytes - self._prev_net_tx_bytes) / dt / 1024.0)
            self._prev_net_rx_bytes, self._prev_net_tx_bytes, self._prev_net_time = rx_bytes, tx_bytes, now
            return
