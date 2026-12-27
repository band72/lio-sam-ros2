"""Prints how many scans and IMU messages came in, every second. Needs the ROS 2 environment.

usage: python3 -m plugins.ouster_drv.rates     prints lines such as "10 100"
"""
import rclpy
from sensor_msgs.msg import Imu, PointCloud2

from .driver import TOPICS


def main():
    rclpy.init()
    node = rclpy.create_node("ouster_rates")
    counts = [0, 0]

    def count(which):
        counts[which] += 1

    for which, (kind, topic) in enumerate(zip((PointCloud2, Imu), TOPICS)):
        # raw: a scan is several MB, and only its arrival matters. 10: reliable, or big scans get lost on the way here
        node.create_subscription(kind, topic, lambda _, w=which: count(w), 10, raw=True)

    def show():
        print(*counts, flush=True)
        counts[:] = 0, 0

    node.create_timer(1.0, show)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
