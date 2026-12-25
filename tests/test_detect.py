"""Tests of plugins/params/detect.py and scripts/convert_livox_bag.py. Needs the ROS 2 environment.

usage: python3 tests/test_detect.py
"""
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

try:
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu, PointCloud2, PointField
except ImportError:
    raise unittest.SkipTest("no ROS 2 environment")

REPO = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(REPO), str(REPO / "scripts")]
import convert_livox_bag as livox  # noqa: E402
from plugins.params import detect, sensors  # noqa: E402
from plugins.params.settings import SETTINGS  # noqa: E402

CLOUD, IMU, CUSTOM = detect.CLOUD, detect.IMU, "livox_ros_driver2/msg/CustomMsg"
KINDS = {"f4": 7, "f8": 8, "u1": 2, "u2": 4, "u4": 6}


def cloud(kind, height=1, frame="lidar", **columns):
    kind = np.dtype(kind)
    n = len(next(iter(columns.values())))
    data = np.zeros(n, kind)
    for name, values in columns.items():
        data[name] = values
    message = PointCloud2(height=height, width=n // height, point_step=kind.itemsize, data=data.tobytes(), is_dense=True,
                          fields=[PointField(name=c, offset=kind.fields[c][1], datatype=KINDS[kind[c].str[1:]], count=1)
                                  for c in kind.names])
    message.header.frame_id = frame
    return message


def ouster(channels, columns, ring="u1", frame="os_lidar"):
    return cloud([("x", "f4"), ("t", "u4"), ("ring", ring)], channels, frame, ring=np.repeat(np.arange(channels), columns))


def velodyne(channels):
    return cloud([("x", "f4"), ("ring", "u2"), ("time", "f4")], ring=np.arange(500) % channels)


def imus(g=9.8, measured=True, n=20):
    out = [Imu() for _ in range(n)]
    for i, m in enumerate(out):
        m.linear_acceleration.z = g
        m.orientation.w, m.orientation.z = 1.0, (0.001 * i if measured else 0.0)
    return out


def custom(points, stamp=(5, 10), frame="livox_frame"):
    """A serialized CustomMsg; points are (ns, x, y, z, reflectivity, tag, line)."""
    name = frame.encode() + b"\0"
    body = struct.pack("<iII", *stamp, len(name)) + name
    body = body.ljust(-(-len(body) // 8) * 8, b"\0") + struct.pack("<QIB3xI", 0, len(points), 1, len(points))
    for i, p in enumerate(points):
        body += struct.pack("<IfffBBB", *p) + b"\0" * (i + 1 < len(points))
    return b"\0\1\0\0" + body


def found(topics):
    return detect.identify({t: k for t, (k, _) in topics.items()}, lambda t, n: topics[t][1][:n])


class DetectTest(unittest.TestCase):
    def test_ouster(self):
        for ring in ("u1", "u2"):
            f = found({"/ouster/points": (CLOUD, [ouster(64, 1024, ring)]), "/ouster/imu": (IMU, imus(measured=False)),
                       "/imu/data": (IMU, imus())})
            self.assertEqual((f["sensor"], f["N_SCAN"], f["Horizon_SCAN"], f["imuTopic"]), ("ouster", 64, 1024, "/ouster/imu"))
            values = sensors.for_recording(f, {})
            self.assertEqual((values["imuHasOrientation"], values["extrinsicRot"]), (False, sensors.HALF_TURN))
        f = found({"/p": (CLOUD, [ouster(128, 2048, frame="os_sensor")]), "/i": (IMU, imus(measured=False))})
        self.assertEqual((f["N_SCAN"], sensors.for_recording(f, {})["extrinsicRot"]), (128, sensors.IDENTITY))

    def test_velodyne(self):
        f = found({"/points_raw": (CLOUD, [velodyne(16)]), "/a": (IMU, imus(measured=False)), "/b": (IMU, imus())})
        self.assertEqual((f["sensor"], f["N_SCAN"], f["Horizon_SCAN"], f["imuTopic"], f["orientation"]),
                         ("velodyne", 16, 1800, "/b", True))

    def test_livox(self):
        kind = livox.POINT_OUT
        for lines, name in ((4, "Inside the Mid-360"), (6, "Inside the Avia")):
            f = found({"/livox/lidar": (CLOUD, [cloud(kind, line=np.arange(600) % lines)]), "/livox/imu": (IMU, imus(1.0, False))})
            self.assertEqual((f["sensor"], f["N_SCAN"], f["in_g"]), ("livox", lines, True))
            self.assertEqual(sensors.imu_name({**{n: s.default for n, s in SETTINGS.items()}, **sensors.for_recording(f, {})}), name)
        f = found({"/livox/lidar": (CUSTOM, []), "/livox/imu": (IMU, imus())})
        self.assertEqual((f.get("sensor"), f["convert"]), (None, "livox"))

    def test_recordings_that_cannot_work_say_why(self):
        xyz = cloud([("x", "f4")], x=[1])
        no_time = cloud([("x", "f4"), ("ring", "u2")], x=[1])
        for topics, says in (({}, "No lidar"), ({"/p": (CLOUD, [xyz])}, "no ring"), ({"/p": (CLOUD, [no_time])}, "no time"),
                             ({"/v": ("velodyne_msgs/msg/VelodyneScan", [])}, "raw packets"),
                             ({"/p": (CLOUD, [velodyne(16)])}, "without an IMU")):
            self.assertIn(says, sensors.describe(found(topics)))
        both = found({"/xyz": (CLOUD, [xyz]), "/p": (CLOUD, [velodyne(32)]), "/i": (IMU, imus())})
        self.assertEqual((both["pointCloudTopic"], both["N_SCAN"], both["clouds"]), ("/p", 32, ["/xyz", "/p"]))


class LivoxTest(unittest.TestCase):
    POINTS = [(0, 1.0, 2.0, 3.0, 9, 0x10, 0), (100_000, 4.0, 5.0, 6.0, 255, 0x20, 3)]

    def test_message(self):
        for frame in ("", "a", "abc", "livox_frame"):  # the length of the name moves what follows
            c = livox.to_cloud(custom(self.POINTS, frame=frame))
            self.assertEqual((c.header.frame_id, c.width, list(detect.column(c, "line"))), (frame, 2, [0, 3]))
            self.assertEqual(list(detect.column(c, "z")), [3, 6])
            self.assertEqual(list(detect.column(c, "timestamp") - 5_000_000_010), [0, 100_000])
        self.assertEqual(livox.to_cloud(custom([])).width, 0)
        with self.assertRaisesRegex(ValueError, "cut off"):
            livox.decode(custom(self.POINTS)[:-25])

    def test_recording(self):
        with tempfile.TemporaryDirectory() as folder:
            source, out = f"{folder}/in", f"{folder}/out"
            writer = rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=source, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
            for i, (name, kind) in enumerate((("/livox/lidar", CUSTOM), ("/livox/imu", IMU), ("/chat", "std_msgs/msg/String"))):
                writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=kind, serialization_format="cdr"))
            for i, m in enumerate(imus(1.0, False)):
                writer.write("/livox/lidar", custom(self.POINTS), i)
                writer.write("/livox/imu", serialize_message(m), i)
            writer.close()
            script = [sys.executable, str(REPO / "scripts/convert_livox_bag.py"), source, "-o", out]
            self.assertIn("PROGRESS 100", subprocess.run(script, capture_output=True, text=True, check=True).stdout)
            f = detect.read_recording(out)
            self.assertEqual((f["sensor"], f["N_SCAN"], f["pointCloudTopic"], f["imuTopic"]), ("livox", 4, "/livox/lidar", "/livox/imu"))
            self.assertEqual(subprocess.run(script, capture_output=True).returncode, 2)  # never overwrites


if __name__ == "__main__":
    unittest.main()
