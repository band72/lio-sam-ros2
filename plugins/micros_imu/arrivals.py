"""Prints what comes from the sensor, every second. Needs the ROS 2 environment.

usage: python3 -m plugins.micros_imu.arrivals     prints lines of JSON such as
{"imu": 250, "ready": true, "tilt": 0.2, "corrections": 1, "position": "RTK Fixed", "accuracy": 0.014}
"""
import json
import math

from .driver import IMU, POSITION

CORRECTIONS, STATUS = "/rtcm", "/ekf/status"
QUALITY = {0: "3D Fix", 1: "SBAS", 2: "RTK"}  # NavSatFix's status
OLD = 3  # seconds after which a position no longer counts
GRAVITY = 9.8


def tilt(imu):
    """How many degrees the orientation is off from gravity. None while the sensor is moved: then it feels more than gravity."""
    x, y, z = (getattr(imu.linear_acceleration, axis) for axis in "xyz")
    felt = math.hypot(x, y, z)
    if abs(felt - GRAVITY) > 0.5 or math.hypot(*(getattr(imu.angular_velocity, axis) for axis in "xyz")) > 0.1:
        return None
    a, b, c, d = (getattr(imu.orientation, axis) for axis in "xyzw")
    up = 2 * (a * c - b * d) * x + 2 * (b * c + a * d) * y + (1 - 2 * (a * a + b * b)) * z  # what it feels, turned upright: the height
    return round(math.degrees(math.acos(max(-1.0, min(1.0, up / felt)))), 1)


class Arrivals:
    """types: gives the class of a message type, such as "sensor_msgs/msg/Imu". unpack(data, class) gives the message."""

    def __init__(self, node, types, unpack):
        self.imu = self.corrections = 0
        self.last, self.unpack, self.kind = None, unpack, types("sensor_msgs/msg/Imu")
        self.quality = self.state = self.accuracy = None
        self.age = OLD
        node.create_subscription(self.kind, IMU, self._imu, 1000, raw=True)  # raw: only one in a second is looked at
        node.create_subscription(types("sensor_msgs/msg/NavSatFix"), POSITION, self._position, 10)
        for name, topic, heard in (("rtcm_msgs/msg/Message", CORRECTIONS, self._corrections),
                                   ("microstrain_inertial_msgs/msg/HumanReadableStatus", STATUS, self._status)):
            try:
                node.create_subscription(types(name), topic, heard, 10)
            except ModuleNotFoundError:  # these come with MicroStrain's programs
                pass

    def second(self):
        """What came in since the last call, which was a second ago."""
        ready, off = False, None
        if self.last is not None:
            imu, self.last = self.unpack(self.last, self.kind), None
            ready = any(getattr(imu.linear_acceleration, axis) for axis in "xyz")  # the filter sends zeros until it has started
            off = tilt(imu) if ready else None
        self.age += 1
        position = accuracy = None
        if self.age <= OLD:
            position = QUALITY.get(self.quality, "No Fix")
            if self.quality in QUALITY:
                accuracy = self.accuracy
            if position == "RTK" and self.state in ("RTK Fixed", "RTK Float"):  # which of the two, only the driver's own message says
                position = self.state
        said = {"imu": self.imu, "ready": ready, "tilt": off, "corrections": self.corrections, "position": position,
                "accuracy": accuracy}
        self.imu = self.corrections = 0
        return said

    def _imu(self, data):
        self.imu += 1
        self.last = data

    def _corrections(self, _):
        self.corrections += 1

    def _position(self, message):
        self.age = 0
        self.quality = message.status.status
        self.accuracy = round(math.sqrt(message.position_covariance[0]), 3)

    def _status(self, message):
        self.state = message.gnss_state


def main():
    import rclpy
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    rclpy.init()
    node = rclpy.create_node("micros_arrivals")
    arrivals = Arrivals(node, get_message, deserialize_message)
    node.create_timer(1.0, lambda: print(json.dumps(arrivals.second()), flush=True))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
