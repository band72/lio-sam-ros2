"""Tests of LIO-SAM's own programs, as built. They run in a ROS domain and a home folder of their own.

usage: source install/setup.bash && python3 tests/test_nodes.py
"""
import os
import shutil
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

os.environ["ROS_DOMAIN_ID"] = str(1 + os.getpid() % 100)
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
try:
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PointStamped
    from lio_sam.msg import CloudInfo
    from lio_sam.srv import SaveMap
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Log
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    PROGRAMS = Path(get_package_prefix("lio_sam"), "lib", "lio_sam")
except (ImportError, LookupError) as e:
    raise unittest.SkipTest(f"needs ROS 2 and a built LIO-SAM: {e}")

SETTINGS = Path(__file__).resolve().parent.parent / "config" / "params_survey_grade.yaml"
RELIABLE, BEST_EFFORT = ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT
CHANNELS, COLUMNS, TURN, START = 16, 512, np.radians(60), 1000.0  # TURN: rad/s, to the left
SHIFTS = np.array([9, 3, -3, -9] * 4)  # how far an Ouster's channels point to the side, in columns


def stamp(seconds):
    ns = round(seconds * 1e9)
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def scan(destaggered):
    """One turn of an Ouster, in the order its driver writes it. The intensity numbers the points."""
    ring, column = np.mgrid[:CHANNELS, :COLUMNS]
    side, up = -2 * np.pi * (column + SHIFTS[ring]) / COLUMNS, np.radians(2.0 * (ring - 8))
    points = np.zeros((CHANNELS, COLUMNS), [(n, "<f4") for n in ("x", "y", "z", "intensity")] + [("t", "<u4"), ("ring", "<u2")])
    points["x"], points["y"], points["z"] = 10 * np.cos(up) * np.cos(side), 10 * np.cos(up) * np.sin(side), 10 * np.sin(up)
    points["intensity"], points["ring"] = np.arange(points.size).reshape(points.shape), ring
    points["t"] = column * (0.1e9 / COLUMNS)
    if destaggered:  # as ouster-ros does by default: each channel is turned back, and its times go with it
        points = np.stack([np.roll(row, shift) for row, shift in zip(points, SHIFTS)])
    return points


def cloud(points, seconds):
    kinds = {"<f4": PointField.FLOAT32, "<u4": PointField.UINT32, "<u2": PointField.UINT16}
    message = PointCloud2(height=CHANNELS, width=COLUMNS, point_step=points.itemsize, row_step=points.itemsize * COLUMNS,
                          is_dense=bool(np.isfinite(points["x"]).all()))
    message.header.stamp, message.header.frame_id = stamp(seconds), "os_lidar"
    message.fields = [PointField(name=n, offset=o, datatype=kinds[k.str], count=1) for n, (k, o) in points.dtype.fields.items()]
    message.data = points.tobytes()
    return message


class NodeTest(unittest.TestCase):
    def setUp(self):
        self.home = Path(tempfile.mkdtemp(prefix="lio-sam-home-"))
        self.logs = tempfile.mkdtemp(prefix="lio-sam-logs-")
        self.addCleanup(shutil.rmtree, self.logs, ignore_errors=True)
        self.addCleanup(shutil.rmtree, self.home, ignore_errors=True)
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node("test")
        self.addCleanup(self.node.destroy_node)

    def start(self, program, **settings):
        """Never with the real home folder: these programs write to it."""
        settings = {"pointCloudTopic": "/ouster/points", "imuTopic": "/ouster/imu", "sensor": "ouster", "N_SCAN": CHANNELS,
                    "Horizon_SCAN": COLUMNS, "imuHasOrientation": "false", **settings}
        command = [PROGRAMS / f"lio_sam_{program}", "--ros-args", "--params-file", SETTINGS]
        for name, value in settings.items():
            command += ["-p", f"{name}:={value}"]
        process = subprocess.Popen(command, env={**os.environ, "HOME": str(self.home), "ROS_LOG_DIR": self.logs},
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(self.stop, process)
        return process

    def stop(self, process):
        process.send_signal(signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

    def wait(self, done, what, seconds=8.0):
        end = time.monotonic() + seconds
        while not done():
            if time.monotonic() > end:
                self.fail(f"{what}: not within {seconds:g} s")
            rclpy.spin_once(self.node, timeout_sec=0.02)


class Sensors(NodeTest):
    def publishers(self, reliability):
        qos = QoSProfile(depth=1000, reliability=reliability)
        return self.node.create_publisher(PointCloud2, "/ouster/points", qos), self.node.create_publisher(Imu, "/ouster/imu", qos)

    def corrected(self, points, reliability=RELIABLE, **settings):
        """The points of a scan after imageProjection took out a steady turn."""
        clouds, imu = self.publishers(reliability)
        received = []
        self.node.create_subscription(PointCloud2, "lio_sam/deskew/cloud_deskewed", received.append, 10)
        self.start("imageProjection", **settings)
        self.wait(lambda: clouds.get_subscription_count() and imu.get_subscription_count()
                  and self.node.count_publishers("lio_sam/deskew/cloud_deskewed"), "imageProjection takes the sensors' topics")
        for i in range(120):
            message = Imu()
            message.header.stamp = stamp(START - 0.5 + i / 100)
            message.linear_acceleration.z, message.angular_velocity.z = 9.80511, TURN
            imu.publish(message)
            time.sleep(0.001)
        time.sleep(0.3)
        for i in range(3):  # it works on a scan once it has two more
            clouds.publish(cloud(points, START + i / 10))
            time.sleep(0.05)
        self.wait(lambda: received, "imageProjection gives a corrected scan")
        message = received[0]
        values = np.frombuffer(bytes(message.data), np.uint8).reshape(-1, message.point_step)
        offsets = {f.name: f.offset for f in message.fields}
        return np.stack([values[:, offsets[n]:offsets[n] + 4].copy().view("<f4")[:, 0] for n in ("x", "y", "z", "intensity")], 1)

    def assert_turn_removed(self, points, result):
        before = np.sort(points.ravel(), order="intensity")
        self.assertGreater(len(result), 0.99 * before.size)
        before = before[result[:, 3].astype(int)]
        turned = TURN * before["t"] * 1e-9
        x = before["x"] * np.cos(turned) - before["y"] * np.sin(turned)
        y = before["x"] * np.sin(turned) + before["y"] * np.cos(turned)
        off = np.hypot(result[:, 0] - x, result[:, 1] - y)
        self.assertLess(off.max(), 0.02, f"a point 10 m away is {off.max():.2f} m off")

    def test_motion_is_corrected_in_the_order_measured(self):
        points = scan(destaggered=False)
        self.assert_turn_removed(points, self.corrected(points))

    def test_motion_is_corrected_in_the_drivers_default_order(self):
        points = scan(destaggered=True)
        self.assert_turn_removed(points, self.corrected(points))

    def test_points_without_an_echo_are_left_out(self):
        """Some drivers keep a place for them, with NaN. That used to end the program."""
        points = scan(destaggered=False)
        points["x"][:, 200:300] = points["y"][:, 200:300] = points["z"][:, 200:300] = np.nan
        result = self.corrected(points)
        self.assertGreater(len(result), 0.99 * CHANNELS * (COLUMNS - 100))
        self.assertTrue(np.isfinite(result).all())

    def test_a_velodyne_with_16_channels_needs_no_ring(self):
        """Its channels are 2 degrees apart, so the direction of a point gives its channel."""
        ring, column = np.mgrid[:CHANNELS, :COLUMNS]
        side, up = -2 * np.pi * column / COLUMNS, np.radians(2.0 * ring - 15)
        points = np.zeros(ring.shape, [(n, "<f4") for n in ("x", "y", "z", "intensity", "time")])
        points["x"], points["y"], points["z"] = 10 * np.cos(up) * np.cos(side), 10 * np.cos(up) * np.sin(side), 10 * np.sin(up)
        points["intensity"], points["time"] = np.arange(points.size).reshape(points.shape), column * (0.1 / COLUMNS)
        result = self.corrected(points, sensor="velodyne")
        self.assertGreater(len(result), 0.99 * points.size)
        numbers = result[:, 3].astype(int)
        self.assertTrue((np.diff(numbers // COLUMNS) >= 0).all(), "the channels are mixed up")

    def test_downsample_rate_below_1_is_refused(self):
        """0 used to end the program at the first scan, without a word."""
        for rate in (0, -1):
            with self.subTest(rate=rate):
                self.assertEqual(self.start("imageProjection", downsampleRate=rate).wait(8), 1)

    def missing(self, imu_times, scan_times):
        """What imageProjection's log says is missing from messages of these times."""
        clouds, imu = self.publishers(RELIABLE)
        log = []
        self.node.create_subscription(Log, "/rosout", lambda m: log.append(m.msg), QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.start("imageProjection")
        self.wait(lambda: clouds.get_subscription_count() and imu.get_subscription_count() and log, "imageProjection starts")
        for seconds in imu_times:
            message = Imu()
            message.header.stamp, message.linear_acceleration.z = stamp(START + seconds), 9.80511
            imu.publish(message)
            time.sleep(0.001)
        for seconds in scan_times:
            clouds.publish(cloud(scan(destaggered=False), START + seconds))
            time.sleep(0.05)
        self.wait(lambda: log.count("cloudHandler called") == len(scan_times), "all scans")
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return sorted(line for line in log if line.startswith("Missing"))

    def test_gaps_in_the_data_are_in_the_log(self):
        """A driver or a recording can lose messages without a word."""
        imu = [i / 100 for i in range(100) if not 40 < i < 60]
        self.assertEqual(self.missing(imu, (0, 0.1, 0.2, 0.5, 0.6)),
                         ["Missing IMU data: nothing for 0.20 s.", "Missing lidar data: nothing for 0.30 s."])

    def test_complete_data_is_not_called_missing(self):
        """Also when the messages do not come at exactly the same pace, or a recording starts again."""
        imu, scans = [i / 100 + 0.004 * (i % 2) for i in range(60)], (0, 0.1, 0.204, 0.296, 0.4)
        self.assertEqual(self.missing(imu + imu, scans + scans), [])

    def test_best_effort_sensors_are_heard(self):
        points = scan(destaggered=False)
        self.assertGreater(len(self.corrected(points, BEST_EFFORT)), 0)

    def test_best_effort_imu_is_heard_by_preintegration(self):
        _, imu = self.publishers(BEST_EFFORT)
        self.start("imuPreintegration")
        self.wait(imu.get_subscription_count, "imuPreintegration takes the IMU's topic")

    def test_reliable_sensors_stay_reliable(self):
        """Or scans of a converted recording are lost whenever mapping falls behind."""
        clouds, imu = self.publishers(RELIABLE)
        self.start("imageProjection")
        self.start("imuPreintegration")
        self.wait(lambda: clouds.get_subscription_count() == 1 and imu.get_subscription_count() == 2, "both take the sensors' topics")
        for topic in ("/ouster/points", "/ouster/imu"):
            for info in self.node.get_subscriptions_info_by_topic(topic):
                self.assertEqual(info.qos_profile.reliability, RELIABLE, topic)


class Landmarks(NodeTest):
    def test_a_target_is_reported_as_seen_from_the_lidar(self):
        """On the topic in the settings, from a driver that publishes best effort."""
        points = scan(destaggered=False)
        points["intensity"] = 10
        pole = points[:, 100]  # one above the other, 5 m ahead and 1 m to the left
        pole["x"], pole["y"], pole["z"], pole["intensity"] = 5, 1, np.linspace(0, 0.6, CHANNELS), 200
        clouds = self.node.create_publisher(PointCloud2, "/ouster/points", QoSProfile(depth=5, reliability=BEST_EFFORT))
        targets, landmarks = [], []
        self.node.create_subscription(PointStamped, "lio_sam/detected_target", targets.append, 10)
        self.node.create_subscription(PointStamped, "lio_sam/landmark", landmarks.append, 10)
        self.start("targetDetector")
        self.wait(lambda: clouds.get_subscription_count() and self.node.count_publishers("lio_sam/detected_target"),
                  "targetDetector takes the lidar's topic")
        time.sleep(0.3)
        clouds.publish(cloud(points, START))
        self.wait(lambda: targets, "the target")
        at = targets[0].point
        self.assertEqual(targets[0].header.frame_id, "os_lidar")
        np.testing.assert_allclose((at.x, at.y, at.z), (5, 1, 0.3), atol=0.01)
        self.assertEqual(landmarks, [], "only surveyed positions are landmarks")

    def drive(self, frame):
        """Drives 6 m ahead, with a landmark 10 m to the left on the way. Returns how far to the left the path ends."""
        scans = self.node.create_publisher(CloudInfo, "lio_sam/feature/cloud_info", QoSProfile(depth=10))
        landmark = self.node.create_publisher(PointStamped, "lio_sam/landmark", QoSProfile(depth=10))
        path = []
        self.node.create_subscription(Odometry, "lio_sam/mapping/odometry", path.append, 10)
        self.start("mapOptimization")
        self.wait(lambda: scans.get_subscription_count() and landmark.get_subscription_count()
                  and self.node.count_publishers("lio_sam/mapping/odometry"), "mapOptimization starts")
        time.sleep(0.3)
        for i in range(5):
            if i == 3:
                message = PointStamped()
                message.header.stamp, message.header.frame_id = stamp(START + 2), frame
                message.point.x, message.point.y = 2.0, 10.0
                landmark.publish(message)
                time.sleep(0.3)
            info = CloudInfo(imu_available=1, odom_available=int(i > 0), initial_guess_x=2.0 * max(0, i - 1))
            info.header.stamp = stamp(START + i)
            scans.publish(info)
            self.wait(lambda: len(path) > i, f"position {i}")
        self.assertAlmostEqual(path[-1].pose.pose.position.x, 6, delta=0.1)
        return path[-1].pose.pose.position.y

    def test_a_surveyed_position_moves_the_map(self):
        self.assertAlmostEqual(self.drive("map"), 10, delta=0.5)

    def test_a_position_seen_from_the_lidar_does_not(self):
        """It says where a target is from the vehicle, and not where the vehicle is."""
        self.assertAlmostEqual(self.drive("os_lidar"), 0, delta=0.01)


class Saving(NodeTest):
    def setUp(self):
        super().setUp()
        self.mine = self.home / "maps" / "earlier" / "notes.txt"
        self.mine.parent.mkdir(parents=True)
        self.mine.write_text("mine")

    def save(self, destination):
        client = self.node.create_client(SaveMap, "/lio_sam/save_map")
        self.wait(client.service_is_ready, "mapOptimization offers to save the map")
        answer = client.call_async(SaveMap.Request(resolution=0.0, destination=destination))
        self.wait(answer.done, "an answer")
        return answer.result().success

    def test_the_home_folder_itself_is_refused(self):
        self.start("mapOptimization")
        for destination in ("/", "//", "/.", "/maps/..", "/../elsewhere"):
            with self.subTest(destination=destination):
                self.assertFalse(self.save(destination))
                self.assertTrue(self.mine.exists(), "the home folder was emptied")
                self.assertFalse((self.home / "GlobalMap.pcd").exists())

    def test_saving_keeps_other_files_in_the_folder(self):
        self.start("mapOptimization")
        self.assertTrue(self.save("/maps/earlier/"))
        self.assertTrue(self.mine.exists(), "a file that is not a map was deleted")
        self.assertTrue((self.mine.parent / "GlobalMap.pcd").exists())

    def test_saving_makes_a_new_folder(self):
        self.start("mapOptimization")
        self.assertTrue(self.save("/maps/new/run 1"))
        self.assertTrue((self.home / "maps" / "new" / "run 1" / "GlobalMap.pcd").exists())

    def test_saving_at_the_end_does_not_empty_the_home_folder(self):
        process = self.start("mapOptimization", savePCD="true", savePCDDirectory='"/"')
        self.wait(lambda: self.node.count_publishers("lio_sam/mapping/path"), "mapOptimization starts")
        self.stop(process)
        self.assertTrue(self.mine.exists(), "the home folder was emptied")


if __name__ == "__main__":
    unittest.main()
