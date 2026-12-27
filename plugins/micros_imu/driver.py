"""Runs MicroStrain's own ROS 2 driver, and its program that fetches RTK corrections. No window here.

The settings started from https://github.com/band72/3dmg-q7-gnss-imu. That uses the driver's /imu/data, in which a real GQ7 (firmware
1.0.08, driver 4.8.0) had its orientation the wrong way round: tilted by 16 degrees, it was 31 degrees off from gravity. The filter's
/ekf/imu/data was right to half a degree, so that is used here.
"""
import json
import os
import re
import sys
from pathlib import Path

from ..programs import settings_folder
from .sensor import SensorError

IMU, POSITION = "/ekf/imu/data", "/gnss_1/llh_position"
KINDS = "GQ7", "GX5"
RATES = 100, 250, 500  # IMU messages a second. LIO-SAM asks for 200 or more
USUAL_RATE = 250
LOGIN = {"host": "", "port": 2101, "mountpoint": "", "username": "", "password": ""}
ARRIVALS = [sys.executable, "-m", "plugins.micros_imu.arrivals"]  # prints what came in, every second


class PackageMissing(Exception):
    """A program that is needed is not installed. The text says how to get it."""


def _write(name, text):
    """Only the user can read it, from the start: the login for the corrections is in some of these files."""
    path = settings_folder() / name
    path.parent.mkdir(parents=True, exist_ok=True)
    new = path.with_name(name + ".new")
    new.unlink(missing_ok=True)
    with open(os.open(new, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w", encoding="utf-8") as file:
        file.write(text)
    os.replace(new, path)
    return str(path)


def _write_parameters(name, values):
    return _write(name, "# Written by LIO-SAM Studio each time it connects to a MicroStrain sensor\n/**:\n  ros__parameters:\n" +
                  "".join(f"    {k}: {json.dumps(v)}\n" for k, v in values.items()))


def write_settings(sensor, rate, corrections):
    """The driver's settings for this sensor; returns the file. All others are the driver's own. Raises SensorError."""
    gq7 = "GQ7" in sensor.model
    values = {"port": sensor.port, "baudrate": 115200, "set_baud": False, "save_settings": False,
              "timestamp_source": 2,  # UTC, as evenly spaced as the sensor measures
              "use_enu_frame": True,  # x forward, y left, z up, as LIO-SAM needs it. The sensor's own z axis points down
              "tf_mode": 0,
              "filter_imu_data_rate": rate, "filter_use_compensated_accel": True,  # with gravity, which LIO-SAM needs
              "imu_data_rate": 100,  # not used, but the driver takes the time from it. Without it, messages above share a time stamp
              "imu_data_raw_rate": 0, "imu_mag_data_rate": 0, "imu_pressure_data_rate": 0,
              "filter_odometry_earth_data_rate": 0, "filter_odometry_map_data_rate": 0,
              "rtk_dongle_enable": gq7, "ntrip_interface_enable": corrections, "nmea_message_config": corrections}
    if gq7:
        values.update(gnss1_antenna_offset_source=0, gnss2_antenna_offset_source=0)  # where the antennas are: as the sensor has it
    if corrections:
        if not sensor.aux:
            raise SensorError("The second USB port of the GQ7 was not found. It takes in the corrections. "
                              "Unplug the sensor and plug it in again, or empty the server field to work without corrections.")
        values.update(aux_port=sensor.aux, aux_baudrate=921600,
                      gnss1_nmea_gga_data_rate=1, gnss1_nmea_talker_id=1)  # the server wants to know where the sensor is
    return _write_parameters("micros_driver.yaml", values)


def write_corrections(login):
    """The settings of the program that fetches the corrections; returns the file."""
    return _write_parameters("micros_corrections.yaml", {
        **login, "authenticate": bool(login["username"]), "rtcm_message_package": "rtcm_msgs", "rtcm_frame_id": "odom",
        "nmea_max_length": 128, "nmea_min_length": 3,
        "reconnect_attempt_max": 10, "reconnect_attempt_wait_seconds": 5, "rtcm_timeout_seconds": 30})


def checked_login(host, port, mountpoint, username, password):
    """The login as typed, or None if there is no server. Raises ValueError, in words for the user."""
    host, _, _ = re.sub(r"^\w+://", "", host.strip()).partition("/")
    host, colon, pasted = host.partition(":")
    if not host:
        return None
    port = (pasted if colon else port).strip()
    if not port.isdecimal() or not 0 < int(port) < 65536:
        raise ValueError("The port of the correction server is a number, mostly 2101.")
    mountpoint, username = mountpoint.strip().strip("/"), username.strip()
    if not mountpoint:
        raise ValueError("The correction server needs a mountpoint. Its operator has a list of them.")
    if username and not password:
        raise ValueError("The password for the correction server is missing.")
    if password and not username:
        raise ValueError("The user name for the correction server is missing.")
    return {"host": host, "port": int(port), "mountpoint": mountpoint, "username": username, "password": password}


def remember(kind, rate, login):
    _write("micros_imu.json", json.dumps({"kind": kind, "rate": rate, "login": login}, indent=1, ensure_ascii=False))


def remembered():
    """(kind, rate, login) as used last."""
    try:
        found = json.loads((settings_folder() / "micros_imu.json").read_text(encoding="utf-8"))
        kind, rate, login = found["kind"], found["rate"], found["login"]
        if kind in KINDS and rate in RATES and login.keys() == LOGIN.keys() and all(type(login[k]) is type(v) for k, v in LOGIN.items()):
            return kind, rate, login
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        pass
    return KINDS[0], USUAL_RATE, dict(LOGIN)


def _installed(package):
    if not any((Path(folder) / "share" / package / "package.xml").is_file()
               for folder in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep) if folder):
        raise PackageMissing("A program for this is not installed yet. To install it, run in a terminal:\n"
                             f"sudo apt install ros-{os.environ.get('ROS_DISTRO') or 'jazzy'}-{package.replace('_', '-')}")


def driver_command(settings):
    """Starts the driver with this settings file. Raises PackageMissing."""
    _installed("microstrain_inertial_driver")
    return ["ros2", "launch", "microstrain_inertial_driver", "microstrain_launch.py", f"params_file:={settings}"]


def corrections_command(settings):
    """Starts fetching corrections with this settings file. Raises PackageMissing. The login is not in the command: others could see it."""
    _installed("ntrip_client")
    return ["ros2", "run", "ntrip_client", "ntrip_ros.py", "--ros-args", "--params-file", settings]
