"""Asks an Ouster sensor on the network what it is. No window here.

Firmware 2.0 answers on a TCP port, 2.1 under /cmd/, and 2.2 and newer under /metadata/.
"""
import http.client
import json
import re
import socket
from dataclasses import dataclass

from ..params.sensors import LIDARS
from ..params.settings import IDENTITY

OLDEST = 2, 0       # what the driver accepts
TCP_PORT = 7501
PATIENCE = 4        # seconds


class SensorError(Exception):
    """Why the sensor cannot be used, in words for the user."""


@dataclass(frozen=True)
class Sensor:
    host: str      # the name or address that answered
    model: str     # such as OS-1-64
    serial: str
    firmware: str
    status: str
    mode: str      # points per turn and turns per second, such as 1024x10
    channels: int
    columns: int
    imu: tuple     # where the IMU is, as 4 x 4 numbers, in mm
    lidar: tuple   # where the lidar is

    def describe(self):
        running = "" if self.status == "RUNNING" else f" It reports {self.status}."
        return f"{self.model}, {self.channels} channels, {self.mode}, firmware {self.firmware}.{running}"

    def profile(self):
        """LIO-SAM's settings for this lidar and the IMU inside it, for points in os_lidar."""
        turn = [[self.lidar[4 * r + c] for r in range(3)] for c in range(3)]  # from the sensor's axes to the lidar's
        away = [self.imu[4 * r + 3] - self.lidar[4 * r + 3] for r in range(3)]

        def turned(vector, digits):
            return [round(sum(t * v for t, v in zip(row, vector)), digits) + 0.0 for row in turn]  # + 0.0: no "-0.0"
        columns = [turned([self.imu[4 * r + c] for r in range(3)], 6) for c in range(3)]
        return {"sensor": "ouster", "N_SCAN": self.channels, "Horizon_SCAN": self.columns,
                "lidarMinRange": next(iter(LIDARS["ouster"].values()))["lidarMinRange"],
                "imuHasOrientation": False, "imuAccelerationInG": False,
                "extrinsicTrans": tuple(turned([v / 1000 for v in away], 3)),
                "extrinsicRot": tuple(columns[c][r] for r in range(3) for c in range(3)), "extrinsicRPY": IDENTITY}


def names(text):
    """The names to look for: a sensor is called os-SERIAL.local, or os1-SERIAL.local with older firmware."""
    text = re.sub(r"^https?://|/.*$", "", text.strip())
    if not text:
        raise SensorError("Type the sensor's serial number (12 digits, on its label), its name or its address.")
    return [f"os-{text}.local", f"os1-{text}.local"] if re.fullmatch(r"\d{12}", text) else [text]


def ask(text):
    """The Sensor with this serial number, name or address. Raises SensorError."""
    tried, silent = names(text), []
    for host in tried:
        try:
            return _ask(host)
        except socket.gaierror:  # nobody has this name
            continue
        except (OSError, http.client.HTTPException):
            silent.append(host)
    if silent:
        raise SensorError(f"{silent[0]} does not answer. Wait a minute if it was just switched on.")
    raise SensorError(f"No sensor called {' or '.join(tried)} was found. Is it powered, and plugged in to this computer?")


def _ask(host):
    said = re.search(r"v(\d+)\.(\d+)\.(\d+)", _get(host, "system/firmware"))
    if not said:
        raise SensorError(f"{host} is not an Ouster sensor.")
    firmware, version = said.group()[1:], tuple(int(v) for v in said.groups()[:2])
    if version < OLDEST:
        raise SensorError(f"This sensor has firmware {firmware}. The driver needs {OLDEST[0]}.{OLDEST[1]} or newer. "
                          "Ask Ouster's support for an update that fits this sensor.")
    try:
        info, size, imu, lidar, config = _sections(host, version)
        return Sensor(host, info["prod_line"], info["prod_sn"], firmware, info["status"], config["lidar_mode"],
                      size["pixels_per_column"], size["columns_per_frame"], tuple(imu["imu_to_sensor_transform"]),
                      tuple(lidar["lidar_to_sensor_transform"]))
    except (ValueError, KeyError, TypeError) as e:
        raise SensorError(f"{host} gave an answer that cannot be read: {e!r}") from e


def _sections(host, version):
    wanted = "sensor_info", "lidar_data_format", "imu_intrinsics", "lidar_intrinsics"
    if version >= (2, 1):
        place = "metadata/" if version >= (2, 2) else "cmd/get_"
        texts = [_get(host, f"sensor/{place}{name}") for name in wanted] + [_get(host, "sensor/cmd/get_config_param?args=active")]
    else:
        with socket.create_connection((host.partition(":")[0], TCP_PORT), PATIENCE) as line, line.makefile("rw") as talk:
            texts = []
            for command in [f"get_{name}" for name in wanted] + ["get_config_param active"]:
                talk.write(command + "\n")
                talk.flush()
                texts.append(talk.readline())
    return [json.loads(text) for text in texts]


def _get(host, what):
    connection = http.client.HTTPConnection(host, timeout=PATIENCE)
    try:
        connection.request("GET", f"/api/v1/{what}")
        answer = connection.getresponse()
        text = answer.read().decode(errors="replace")
    finally:
        connection.close()
    if answer.status != 200:
        raise SensorError(f"{host} is not an Ouster sensor, or it is still starting: it answered {answer.status} to {what}.")
    return text
