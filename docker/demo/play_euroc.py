"""Play several EuRoC ROS 1 bags at the same time, one per agent, as ROS 2 topics.

All sequences start together; the original time stamps are kept. Publishes
/robot<N>/camera/image_color (sensor_msgs/Image) and /robot<N>/ground_truth_pose
(geometry_msgs/PointStamped, the Leica position of the dataset, as in evaluation.ipynb).
The original bags contain the Leica topic. For a bag converted from the ASL folders without it,
put mav0/leica0/data.csv next to the bag as <sequence>_leica.csv.
"""
import argparse
import csv
import heapq
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore
from sensor_msgs.msg import Image

IMAGE = "/cam0/image_raw"
TRUTH = "/leica/position"


def stamp_ns(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def bag_messages(reader, topic):
    """Yield (header stamp [ns], message) of one topic."""
    store = get_typestore(Stores.ROS1_NOETIC)
    connections = [c for c in reader.connections if c.topic == topic]
    for connection, _, raw in reader.messages(connections=connections):
        message = store.deserialize_ros1(raw, connection.msgtype)
        yield stamp_ns(message), message


def load_truth(path):
    """Return [(stamp [ns], (x, y, z))] from the bag or from the CSV file next to it."""
    with Reader(path) as reader:
        if TRUTH in reader.topics:
            return [(t, (m.point.x, m.point.y, m.point.z)) for t, m in bag_messages(reader, TRUTH)]
    table = Path(path).with_name(Path(path).stem + "_leica.csv")
    with table.open(encoding="utf-8") as lines:
        return [(int(row[0]), tuple(float(v) for v in row[1:4]))
                for row in csv.reader(lines) if not row[0].startswith("#")]


def messages(path, agent, max_seconds):
    """Yield (seconds since the first image, agent, kind, stamp [ns], data) in time order."""
    truth = load_truth(path)
    with Reader(path) as reader:
        images = bag_messages(reader, IMAGE)
        first = next(images)
        streams = (((t, 0, m) for t, m in images), ((t, 1, p) for t, p in truth))
        merged = heapq.merge(*streams, key=lambda item: item[:2])
        yield 0.0, agent, 0, first[0], first[1]
        for stamp, kind, data in merged:
            offset = max(0.0, (stamp - first[0]) * 1e-9)
            if max_seconds and offset > max_seconds:
                return
            yield offset, agent, kind, stamp, data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bags", nargs="+")
    parser.add_argument("--rate", type=float, default=0.2)
    parser.add_argument("--max-seconds", type=float, default=0.0)
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("euroc_player")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    images, truths, sent = {}, {}, {}
    for agent in range(1, len(args.bags) + 1):
        images[agent] = node.create_publisher(Image, f"/robot{agent}/camera/image_color", qos)
        truths[agent] = node.create_publisher(PointStamped, f"/robot{agent}/ground_truth_pose", qos)
        sent[agent] = 0

    # The agents subscribe once the vocabulary is loaded
    deadline = time.monotonic() + 300
    while any(p.get_subscription_count() == 0 for p in [*images.values(), *truths.values()]):
        if time.monotonic() > deadline:
            raise SystemExit("[player] agents or recorder not ready after 300 s")
        time.sleep(0.5)
    time.sleep(3)

    streams = [messages(bag, i, args.max_seconds) for i, bag in enumerate(args.bags, 1)]
    start = time.monotonic()
    latest = 0.0
    for offset, agent, kind, stamp, data in heapq.merge(*streams, key=lambda m: m[:4]):
        wait = start + offset / args.rate - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        latest = max(latest, -wait)
        out = PointStamped() if kind else Image()
        out.header.stamp.sec, out.header.stamp.nanosec = divmod(stamp, 10**9)
        if kind:
            out.point.x, out.point.y, out.point.z = data
            truths[agent].publish(out)
        else:
            out.height, out.width, out.step = data.height, data.width, data.step
            out.encoding, out.is_bigendian = data.encoding, data.is_bigendian
            out.data = data.data.tobytes()
            images[agent].publish(out)
            sent[agent] += 1
    print(f"[player] images sent {sent}, rate {args.rate}, worst delay {latest:.2f} s", flush=True)
    time.sleep(5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
