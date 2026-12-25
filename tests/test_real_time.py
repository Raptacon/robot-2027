"""
Tells us when REV's simulator works without our help (see ``sim/real_time.py``).

Tests written by Claude.
"""

import subprocess
import sys

import pytest

SCRIPT = """
import time, hal, rev, wpilib
from wpilib.simulation import DriverStationSim
hal.initialize()
spark = rev.SparkMax(wpilib.CANPort.CAN_D0, 15, rev.SparkMax.MotorType.BRUSHLESS)
DriverStationSim.set_enabled(True)
for _ in range(50):
    DriverStationSim.notify_new_data()
    spark.set_voltage(6.0)
    time.sleep(0.02)
print("output", spark.get_applied_output().get())
"""


@pytest.mark.xfail(strict=True, reason="REVLib 2027 beta 1 bug. If this passes, REV fixed it: delete sim/real_time.py")
def test_revs_simulator_runs_in_real_time():
    # A program of its own, as the other tests pause simulated time.
    result = subprocess.run([sys.executable, "-c", SCRIPT], capture_output=True, text=True, timeout=60)
    if result.returncode != 0:
        pytest.exit(f"The check itself failed: {result.stderr[-500:]}", returncode=1)
    assert float(result.stdout.split("output")[-1]) > 0.4
