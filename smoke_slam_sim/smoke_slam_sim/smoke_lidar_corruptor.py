#!/usr/bin/python3
"""
Injects realistic smoke scatter returns into /velodyne_points when smoke is ON.

Subscribes:
  /velodyne_points   (sensor_msgs/PointCloud2)
  /smoke_state       (std_msgs/Bool)

Publishes:
  /velodyne_points_smoke  (sensor_msgs/PointCloud2)
    - smoke OFF: passthrough, identical to input
    - smoke ON:  real points + injected false returns scattered through
                 the smoke volume, with intensity falloff and range noise

Scatter model (approximate real smoke LiDAR behaviour):
  - False returns appear randomly within the smoke volume (floor to ceiling)
  - Range is biased SHORT (smoke backscatter hits near particles first)
  - Intensity of false returns is low (0.0–0.15 of max)
  - Real returns beyond a penetration depth are randomly dropped
    (smoke attenuates the beam; thick smoke blocks far returns)

Usage:
  ros2 run smoke_slam_sim smoke_lidar_corruptor \\
    --ros-args -p scatter_count:=300 -p drop_ratio:=0.4 -p smoke_density:=0.8
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool
import numpy as np
import struct


# Room bounds (must match SDF)
ROOM_X = (-4.9, 4.9)
ROOM_Y = (-4.9, 4.9)
ROOM_Z = (0.05, 2.95)

# LiDAR sensor position relative to robot base (matches SDF lidar_link pose)
LIDAR_Z_OFFSET = 0.25 + 0.2  # lidar_link z + base_link z


class SmokeLidarCorruptor(Node):
    def __init__(self):
        super().__init__('smoke_lidar_corruptor')

        self.declare_parameter('scatter_count', 300)   # false returns per scan
        self.declare_parameter('drop_ratio', 0.4)      # fraction of far real returns dropped
        self.declare_parameter('smoke_density', 0.8)   # 0–1, scales both effects
        self.declare_parameter('max_drop_range', 8.0)  # only drop returns beyond this (m)

        self.scatter_count = self.get_parameter('scatter_count').value
        self.drop_ratio    = self.get_parameter('drop_ratio').value
        self.smoke_density = self.get_parameter('smoke_density').value
        self.max_drop_range = self.get_parameter('max_drop_range').value

        self.smoke_on = False

        self.sub_lidar = self.create_subscription(
            PointCloud2, '/velodyne_points', self._lidar_cb, 10)
        self.sub_smoke = self.create_subscription(
            Bool, '/smoke_state', self._smoke_cb, 10)
        self.pub = self.create_publisher(
            PointCloud2, '/velodyne_points_smoke', 10)

        self.get_logger().info(
            f'Smoke LiDAR corruptor ready  '
            f'scatter={self.scatter_count}  drop={self.drop_ratio}  '
            f'density={self.smoke_density}'
        )

    def _smoke_cb(self, msg: Bool):
        self.smoke_on = msg.data

    def _lidar_cb(self, msg: PointCloud2):
        if not self.smoke_on:
            self.pub.publish(msg)
            return

        # --- Parse existing points ---
        points = self._pc2_to_numpy(msg)  # (N, 4): x y z intensity

        if points is None or len(points) == 0:
            self.pub.publish(msg)
            return

        # --- Drop far real returns (smoke attenuation) ---
        ranges = np.sqrt(points[:, 0]**2 + points[:, 1]**2 + points[:, 2]**2)
        far_mask = ranges > self.max_drop_range
        effective_drop = self.drop_ratio * self.smoke_density
        drop_mask = far_mask & (np.random.rand(len(points)) < effective_drop)
        points = points[~drop_mask]

        # --- Generate false scatter returns in smoke volume ---
        n = int(self.scatter_count * self.smoke_density)
        fx = np.random.uniform(*ROOM_X, n)
        fy = np.random.uniform(*ROOM_Y, n)
        fz = np.random.uniform(*ROOM_Z, n)

        # Bias toward short ranges — smoke backscatter favours near particles.
        # Scale xyz toward sensor origin by a random factor [0.1, 1.0].
        scale = np.random.beta(1.5, 3.0, n)  # skewed toward short range
        fx *= scale
        fy *= scale
        fz = LIDAR_Z_OFFSET + (fz - LIDAR_Z_OFFSET) * scale

        # Low intensity — smoke returns are weak
        fi = np.random.uniform(0.0, 0.15, n)

        false_points = np.column_stack([fx, fy, fz, fi]).astype(np.float32)

        # --- Combine and shuffle ---
        combined = np.vstack([points, false_points])
        np.random.shuffle(combined)

        out_msg = self._numpy_to_pc2(combined, msg.header)
        self.pub.publish(out_msg)

    def _pc2_to_numpy(self, msg: PointCloud2):
        """Extract x, y, z, intensity as (N, 4) float32 array."""
        # Find field offsets
        fields = {f.name: f for f in msg.fields}
        if not all(k in fields for k in ('x', 'y', 'z')):
            return None

        x_off = fields['x'].offset
        y_off = fields['y'].offset
        z_off = fields['z'].offset
        i_off = fields['intensity'].offset if 'intensity' in fields else None

        ps = msg.point_step
        data = np.frombuffer(msg.data, dtype=np.uint8)
        n = msg.width * msg.height

        pts = np.zeros((n, 4), dtype=np.float32)
        pts[:, 0] = np.frombuffer(data[x_off::ps][:n*4], dtype=np.float32)
        pts[:, 1] = np.frombuffer(data[y_off::ps][:n*4], dtype=np.float32)
        pts[:, 2] = np.frombuffer(data[z_off::ps][:n*4], dtype=np.float32)
        if i_off is not None:
            pts[:, 3] = np.frombuffer(data[i_off::ps][:n*4], dtype=np.float32)

        # Remove NaN/inf
        valid = np.isfinite(pts).all(axis=1)
        return pts[valid]

    def _numpy_to_pc2(self, points: np.ndarray, header) -> PointCloud2:
        """Pack (N, 4) float32 array back into PointCloud2 (x y z intensity)."""
        fields = [
            PointField(name='x',         offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y',         offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z',         offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        point_step = 16
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(points)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = point_step
        msg.row_step = point_step * len(points)
        msg.is_dense = True
        msg.data = points.astype(np.float32).tobytes()
        return msg


def main():
    rclpy.init()
    node = SmokeLidarCorruptor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
