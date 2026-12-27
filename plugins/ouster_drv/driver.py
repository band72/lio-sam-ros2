"""Runs Ouster's own ROS 2 driver, in the version that still talks to older sensors. No window here.

build_driver.sh puts it in its own folder, WORKSPACE. A driver installed with apt is not used and not changed.
"""
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

WORKSPACE = Path.home() / "ouster_ws"
TOPICS = CLOUD, IMU = "/ouster/points", "/ouster/imu"
PORTS = 7502, 7503  # where the sensor sends to. Always the same, so that a firewall can let them in
RATES = [sys.executable, "-m", "plugins.ouster_drv.rates"]  # prints how many scans and IMU messages came in, every second
HERE = Path(__file__).resolve().parent


class DriverMissing(Exception):
    """The driver was not built yet."""


def _folder():
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "lio-sam-studio"


def write_settings(host, computer_clock=False):
    """The driver's settings for this sensor; returns the file. All others are the driver's own.

    computer_clock: stamp the data with this computer's time, as a separate IMU's data is, instead of the sensor's.
    """
    values = {"sensor_hostname": host, "lidar_port": PORTS[0], "imu_port": PORTS[1],
              "timestamp_mode": "TIME_FROM_ROS_TIME" if computer_clock else "",
              "proc_mask": "IMU|PCL", "point_cloud_frame": "os_lidar",
              "use_system_default_qos": True,  # reliable: a recording does not lose scans
              "metadata": str(_folder() / "ouster_metadata.json")}
    path = _folder() / "ouster_driver.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("# Written by LIO-SAM Studio each time it connects to an Ouster sensor\n/**:\n  ros__parameters:\n" +
                    "".join(f"    {k}: {json.dumps(v)}\n" for k, v in values.items()), encoding="utf-8")
    return str(path)


def last_sensor():
    """The name of the sensor that was used last, or an empty string."""
    try:
        text = (_folder() / "ouster_driver.yaml").read_text(encoding="utf-8")
        return json.loads(re.search(r"^ *sensor_hostname: (.*)$", text, re.M).group(1))
    except (OSError, ValueError, AttributeError):
        return ""


def command(settings):
    """Starts the driver with this settings file. Raises DriverMissing."""
    setup = WORKSPACE / "install" / "setup.bash"
    if not (WORKSPACE / "install" / "ouster_ros").is_dir() or not setup.is_file():
        raise DriverMissing("The driver for older Ouster sensors is not built yet. To download and build it, run in a terminal:\n"
                            f"{HERE / 'build_driver.sh'}")
    return ["bash", "-c", 'source "$0" && exec ros2 launch ouster_ros driver.launch.py params_file:="$1" viz:=false',
            str(setup), settings]


def ports_free(patience=5):
    """False if another program gets the sensor's data. The driver would share it, and each would have only a part.

    patience: seconds to wait, for a driver that is just being stopped.
    """
    end = time.monotonic() + patience
    while True:
        try:
            for port in PORTS:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as test:
                    test.bind(("", port))
            return True
        except OSError:
            if time.monotonic() > end:
                return False
            time.sleep(0.1)


def firewall_command(host):
    """What lets the sensor's data in, only on the network port the sensor is plugged in to if that can be found out."""
    ports = ",".join(map(str, PORTS))
    try:
        address = socket.getaddrinfo(host.partition(":")[0], None, socket.AF_INET)[0][4][0]
        route = subprocess.run(["ip", "-o", "route", "get", address], capture_output=True, text=True, timeout=5).stdout
        port = re.search(r" dev (\S+)", route).group(1)
        return f"sudo ufw allow in on {port} to any port {ports} proto udp"
    except (OSError, subprocess.SubprocessError, AttributeError):
        return f"sudo ufw allow {ports}/udp"


class Program:
    """A running program. `line` gets each line it prints, `ended` is called at the end; both in another thread.

    It ends when Studio does, also if Studio crashes: `cat` waits for the end of a pipe that only Studio holds open.
    """
    WATCHED = '{ cat; kill -TERM 0; } <&0 >/dev/null 2>&1 & "$@" </dev/null'

    def __init__(self, command, line, ended):
        # In its own group: ros2 launch leaves the driver running if only it is stopped.
        self._process = subprocess.Popen(["bash", "-c", self.WATCHED, "bash", *command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, errors="replace", cwd=HERE.parents[1],
                                         start_new_session=True)
        threading.Thread(target=self._read, args=(line, ended), daemon=True).start()

    @property
    def running(self):
        return self._process.poll() is None

    def stop(self):
        try:
            os.killpg(self._process.pid, signal.SIGTERM)
        except ProcessLookupError:  # it ended by itself
            pass

    def _read(self, line, ended):
        with self._process:
            for text in self._process.stdout:
                line(text.rstrip())
        ended()
