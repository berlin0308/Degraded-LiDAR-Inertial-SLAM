#!/usr/bin/env python3

import os
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


INPUT_TOPIC = os.environ.get("LIDAR_INPUT_TOPIC", "/velodyne_points")
OUTPUT_TOPIC = os.environ.get("LIDAR_OUTPUT_TOPIC", "/velodyne_points_dropped")
KEEP_EVERY_N = max(1, int(os.environ.get("LIDAR_KEEP_EVERY_N", "2")))
DROP_PROBABILITY = float(os.environ.get("LIDAR_DROP_PROBABILITY", "0.0"))
RANDOM_SEED = int(os.environ.get("LIDAR_DROP_SEED", "0"))


class LidarDropRelay(Node):
    def __init__(self) -> None:
        super().__init__("lidar_drop_relay")
        self.publisher = self.create_publisher(PointCloud2, OUTPUT_TOPIC, 10)
        self.subscription = self.create_subscription(
            PointCloud2,
            INPUT_TOPIC,
            self.callback,
            10,
        )
        self.frame_count = 0
        self.forwarded_count = 0
        self.dropped_count = 0
        random.seed(RANDOM_SEED)
        self.create_timer(5.0, self.print_stats)
        self.get_logger().info(
            "LiDAR drop relay started: "
            f"input={INPUT_TOPIC}, output={OUTPUT_TOPIC}, "
            f"keep_every_n={KEEP_EVERY_N}, drop_probability={DROP_PROBABILITY}, "
            f"seed={RANDOM_SEED}"
        )

    def should_forward(self) -> bool:
        keep_by_stride = (self.frame_count % KEEP_EVERY_N) == 0
        keep_by_random = random.random() >= DROP_PROBABILITY
        return keep_by_stride and keep_by_random

    def callback(self, msg: PointCloud2) -> None:
        self.frame_count += 1
        if self.should_forward():
            self.publisher.publish(msg)
            self.forwarded_count += 1
        else:
            self.dropped_count += 1

    def print_stats(self) -> None:
        self.get_logger().info(
            "LiDAR relay stats: "
            f"received={self.frame_count}, forwarded={self.forwarded_count}, dropped={self.dropped_count}"
        )


def main() -> None:
    rclpy.init()
    node = LidarDropRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()