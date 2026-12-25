#!/usr/bin/env python3
"""Turns a ROS 2 recording in Livox's own format (CustomMsg) into one with PointCloud2, which LIO-SAM and RViz read.

Livox's driver writes one or the other (xfer_format). The IMU is copied as it is; other topics are left out.

usage: convert_livox_bag.py RECORDING -o OUTPUT_FOLDER       needs the ROS 2 environment
Prints "PROGRESS <percent>" lines for the Studio.
"""
import argparse
import os
import struct
import sys

import numpy as np

TYPES = ("livox_ros_driver2/msg/CustomMsg", "livox_ros_driver/msg/CustomMsg", "livox_interfaces/msg/CustomMsg")
CLOUD, IMU = "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/Imu"
# CustomPoint: 19 bytes, and each starts at a multiple of 4
POINT_IN = np.dtype({"names": ["time", "x", "y", "z", "reflectivity", "tag", "line"],
                     "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"], "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 20})
# What livox_ros_driver2 writes as PointCloud2
POINT_OUT = np.dtype({"names": ["x", "y", "z", "intensity", "tag", "line", "timestamp"],
                      "formats": ["<f4", "<f4", "<f4", "<f4", "u1", "u1", "<f8"], "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 26})


def decode(raw):
    """(seconds, nanoseconds, frame, points) of a serialized CustomMsg."""
    if raw[1] != 1:
        raise ValueError("big-endian messages are not supported")
    body = memoryview(raw)[4:]  # alignment counts from here
    sec, nanosec, length = struct.unpack_from("<iII", body, 0)
    frame = bytes(body[12:12 + length]).rstrip(b"\0").decode()
    at = -(-(12 + length) // 8) * 8 + 8  # timebase, uint64: the same time as the header
    at += 4 + 4  # point_num, lidar_id and three reserved bytes
    count, = struct.unpack_from("<I", body, at)
    data = bytes(body[at + 4:at + 4 + 20 * count])
    if len(data) < 20 * count - 1:
        raise ValueError("a Livox message is cut off")
    return sec, nanosec, frame, np.frombuffer(data.ljust(20 * count, b"\0"), POINT_IN)


def to_cloud(raw):
    from sensor_msgs.msg import PointCloud2, PointField

    sec, nanosec, frame, points = decode(raw)
    out = np.zeros(len(points), POINT_OUT)
    for name in ("x", "y", "z", "tag", "line"):
        out[name] = points[name]
    out["intensity"] = points["reflectivity"]
    out["timestamp"] = (sec * 1_000_000_000 + nanosec + points["time"].astype(np.int64)).astype("f8")
    kinds = {"f4": PointField.FLOAT32, "u1": PointField.UINT8, "f8": PointField.FLOAT64}
    cloud = PointCloud2(height=1, width=len(out), is_bigendian=False, is_dense=True, point_step=POINT_OUT.itemsize,
                        row_step=POINT_OUT.itemsize * len(out), data=out.tobytes(),
                        fields=[PointField(name=n, offset=POINT_OUT.fields[n][1], datatype=kinds[POINT_OUT[n].str[1:]], count=1)
                                for n in POINT_OUT.names])
    cloud.header.stamp.sec, cloud.header.stamp.nanosec, cloud.header.frame_id = sec, nanosec, frame
    return cloud


def main():
    import rosbag2_py
    from rclpy.serialization import serialize_message

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("-o", "--output", required=True)
    args = ap.parse_args()
    if os.path.exists(args.output):
        print(f"ERROR: {args.output} exists already")
        return 2
    plain = rosbag2_py.ConverterOptions("", "")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.recording, storage_id=""), plain)
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if not set(topics.values()) & set(TYPES):
        print("ERROR: there are no Livox CustomMsg messages in this recording")
        return 2
    info = reader.get_metadata()
    total = sum(t.message_count for t in info.topics_with_message_count if topics.get(t.topic_metadata.name) in (*TYPES, IMU))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"), plain)
    kept = {name: IMU if kind == IMU else CLOUD for name, kind in topics.items() if kind in (*TYPES, IMU)}
    for i, (name, kind) in enumerate(kept.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=kind, serialization_format="cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(kept)))
    done, last = 0, -1
    while reader.has_next():
        name, raw, stamp = reader.read_next()
        writer.write(name, raw if topics[name] == IMU else serialize_message(to_cloud(raw)), stamp)
        done += 1
        percent = int(100 * done / total) if total else 100
        if percent != last:
            print(f"PROGRESS {percent}", flush=True)
            last = percent
    writer.close()
    print(f"Converted {done} messages to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
