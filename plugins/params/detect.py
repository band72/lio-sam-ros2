"""Finds out which lidar and IMU a ROS 2 recording is from, by reading its first messages.

usage: python3 -m plugins.params.detect RECORDING     prints JSON. Needs the ROS 2 environment.
"""
import json
import sys

import numpy as np

CLOUD, IMU = "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/Imu"
LIVOX_OWN = ("livox_ros_driver2/msg/CustomMsg", "livox_ros_driver/msg/CustomMsg", "livox_interfaces/msg/CustomMsg")
PACKETS = ("velodyne_msgs/msg/VelodyneScan", "ouster_msgs/msg/PacketMsg", "ouster_sensor_msgs/msg/PacketMsg",
           "ouster_ros/msg/PacketMsg")
TYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}  # sensor_msgs/PointField


def column(cloud, name):
    """One field of every point in a PointCloud2."""
    field = next(f for f in cloud.fields if f.name == name)
    order = ">" if cloud.is_bigendian else "<"
    data = np.frombuffer(bytes(cloud.data), np.uint8)
    points = len(data) // cloud.point_step
    rows = data[:points * cloud.point_step].reshape(points, cloud.point_step)
    kind = np.dtype(order + TYPES[field.datatype])
    return rows[:, field.offset:field.offset + kind.itemsize].copy().view(kind).ravel()


def nearest(value, choices):
    return min(choices, key=lambda c: abs(c - value))


def lidar(clouds):
    """What the first clouds of a topic say: a dict, with only `problem` in it if LIO-SAM cannot use them."""
    names = {f.name for f in clouds[0].fields}
    if {"line", "timestamp"} <= names:
        lines = max(int(column(c, "line").max(initial=0)) for c in clouds) + 1
        lines = 4 if lines <= 4 else 6 if lines <= 6 else lines
        most = max(np.bincount(column(c, "line")).max(initial=0) for c in clouds)
        columns = 6000 if most <= 6000 else int(np.ceil(most * 1.2 / 1000) * 1000)
        return {"sensor": "livox", "N_SCAN": lines, "Horizon_SCAN": columns}
    if "ring" not in names:
        return {"problem": "The points have no ring (channel) number, which LIO-SAM needs from all but a Velodyne with 16 channels."}
    sensor = "ouster" if "t" in names else "velodyne" if "time" in names else None
    if not sensor:
        return {"problem": "The points have no time that LIO-SAM can read. Velodyne calls it time, Ouster t and Livox timestamp."}
    rings = max(int(column(c, "ring").max(initial=0)) for c in clouds) + 1
    channels = next((n for n in (16, 32, 64, 128) if rings <= n), rings)
    columns = 1800
    if sensor == "ouster":
        first = clouds[0]
        turn = first.width if first.height > 1 else first.width * first.height / channels
        columns = nearest(turn, (512, 1024, 2048, 4096))
    return {"sensor": sensor, "N_SCAN": channels, "Horizon_SCAN": columns}


def imu(samples):
    """Some drivers fill in the same orientation every time instead of measuring one."""
    q = np.array([[s.orientation.x, s.orientation.y, s.orientation.z, s.orientation.w] for s in samples])
    a = np.array([[s.linear_acceleration.x, s.linear_acceleration.y, s.linear_acceleration.z] for s in samples])
    measured = np.linalg.norm(q, axis=1).min() > 0.1 and samples[0].orientation_covariance[0] != -1 \
        and (len(samples) < 5 or np.ptp(q, axis=0).max() > 0)
    return {"orientation": bool(measured), "in_g": bool(np.median(np.linalg.norm(a, axis=1)) < 3)}


def choose_imu(cloud_topic, imus):
    """The IMU from the same driver, as its mounting is known; else one with orientation; else the first."""
    parts = cloud_topic.strip("/").split("/")
    root = "/" + parts[0] + "/" if len(parts) > 1 else None
    beside = [t for t in imus if root and ("/" + t.lstrip("/")).startswith(root)]
    oriented = [t for t in imus if imus[t]["orientation"]]
    return (beside or oriented or list(imus) or [None])[0]


def identify(topics, read):
    """topics: {name: type}. read(topic, n): its first n messages."""
    found = {"clouds": [], "imus": [t for t, kind in topics.items() if kind == IMU], "notes": []}
    problems = []
    for topic in (t for t, kind in topics.items() if kind == CLOUD):
        found["clouds"].append(topic)
        clouds = [c for c in read(topic, 3) if len(c.data)]
        if "sensor" in found or not clouds:
            continue
        what = lidar(clouds)
        if "problem" in what:
            problems.append(f"{topic}: {what['problem']}")
        else:
            found.update(what, pointCloudTopic=topic, frame=clouds[0].header.frame_id)
    own = [t for t, kind in topics.items() if kind in LIVOX_OWN]
    if "sensor" not in found:
        if own:
            found["convert"] = "livox"
            found["notes"].append("Livox's own message format. It must be converted first.")
        elif problems:
            found["notes"] += problems
        elif any(kind in PACKETS for kind in topics.values()):
            found["notes"].append("Only the lidar's raw packets are in this recording. LIO-SAM needs the points from the driver.")
        else:
            found["notes"].append("No lidar points were found in this recording.")
        return found
    imus = {t: imu(s) for t in found["imus"] if (s := read(t, 50))}
    topic = choose_imu(found["pointCloudTopic"], imus)
    if topic is None:
        found["notes"].append("LIO-SAM cannot work without an IMU.")
        return found
    found.update(imus[topic], imuTopic=topic)
    if imus[topic]["orientation"]:
        found["notes"].append("Check the IMU's mounting: a recording does not say it.")
    return found


def read_recording(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=""), rosbag2_py.ConverterOptions("", ""))
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}

    def read(topic, n):
        reader.seek(0)
        reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
        messages = []
        while len(messages) < n and reader.has_next():
            messages.append(deserialize_message(reader.read_next()[1], get_message(topics[topic])))
        return messages

    return identify(topics, read)


if __name__ == "__main__":
    print("FOUND " + json.dumps(read_recording(sys.argv[1])))
