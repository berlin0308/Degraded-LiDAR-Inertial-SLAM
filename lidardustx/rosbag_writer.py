"""
Build ROS 2 sensor_msgs/PointCloud2 (Ouster-like layout for super_odometry) and write rosbag2.

super_odometry Ouster path expects fields compatible with PCL registration in
point_os.h: x,y,z,intensity,t,reflectivity,range (see Cross-Modal-Filtering-SLAM/super_odometry).
"""

from __future__ import annotations

import math
import struct
from pathlib import Path
from collections.abc import Callable

import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

from lidardustx.index import FrameRef

FLOAT32 = 7
UINT32 = 6
UINT16 = 4
POINT_STEP = 32


def _pack_ouster_point_row(
    x: float,
    y: float,
    z: float,
    intensity: float,
    t_ns: int,
    reflectivity: int,
    range_mm: int,
) -> bytes:
    row = struct.pack("<4f", x, y, z, 0.0)
    row += struct.pack("<f", float(intensity))
    row += struct.pack("<I", int(t_ns) & 0xFFFFFFFF)
    row += struct.pack("<H", int(reflectivity) & 0xFFFF)
    row += b"\x00\x00"
    row += struct.pack("<I", int(range_mm) & 0xFFFFFFFF)
    if len(row) != POINT_STEP:
        raise RuntimeError(f"point row size {len(row)} != {POINT_STEP}")
    return row


def points_numpy_to_ouster_blob(points: np.ndarray, scan_duration_ns: int = 100_000_000) -> np.ndarray:
    """
    points: (N,4) float32/float64 — x,y,z,intensity.
    Assigns linear t from 0 .. scan_duration_ns-1 across row order (engineering placeholder).
    """
    if points.ndim != 2 or points.shape[1] < 4:
        raise ValueError("points must be (N,4+) with x,y,z,intensity in first four columns")
    n = points.shape[0]
    chunks: list[bytes] = []
    for i in range(n):
        x, y, z, it = (float(points[i, j]) for j in range(4))
        r = math.hypot(math.hypot(x, y), z)
        range_mm = int(min(max(r * 1000.0, 0.0), 2**32 - 1))
        ref = int(min(max(it, 0.0), 65535.0))
        t_ns = int((i / max(n - 1, 1)) * (scan_duration_ns - 1)) if n > 1 else 0
        chunks.append(_pack_ouster_point_row(x, y, z, it, t_ns, ref, range_mm))
    return np.frombuffer(b"".join(chunks), dtype=np.uint8)


def _make_pointcloud2(
    ts: object,
    stamp_sec: int,
    stamp_nanosec: int,
    frame_id: str,
    data: np.ndarray,
    width: int,
) -> object:
    Header = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]
    PF = ts.types["sensor_msgs/msg/PointField"]
    PC2 = ts.types["sensor_msgs/msg/PointCloud2"]
    fields = [
        PF(name="x", offset=0, datatype=FLOAT32, count=1),
        PF(name="y", offset=4, datatype=FLOAT32, count=1),
        PF(name="z", offset=8, datatype=FLOAT32, count=1),
        PF(name="intensity", offset=16, datatype=FLOAT32, count=1),
        PF(name="t", offset=20, datatype=UINT32, count=1),
        PF(name="reflectivity", offset=24, datatype=UINT16, count=1),
        PF(name="range", offset=28, datatype=UINT32, count=1),
    ]
    h = Header(stamp=Time(sec=int(stamp_sec), nanosec=int(stamp_nanosec)), frame_id=frame_id)
    row_step = POINT_STEP * width
    return PC2(
        header=h,
        height=1,
        width=int(width),
        fields=fields,
        is_bigendian=False,
        point_step=POINT_STEP,
        row_step=row_step,
        data=data,
        is_dense=False,
    )


def _make_imu(
    ts: object,
    stamp_sec: int,
    stamp_nanosec: int,
    frame_id: str,
    g_norm: float = 9.80511,
) -> object:
    Header = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]
    Imu = ts.types["sensor_msgs/msg/Imu"]
    Quaternion = ts.types["geometry_msgs/msg/Quaternion"]
    Vector3 = ts.types["geometry_msgs/msg/Vector3"]
    return Imu(
        header=Header(stamp=Time(sec=int(stamp_sec), nanosec=int(stamp_nanosec)), frame_id=frame_id),
        orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
        orientation_covariance=np.array([-1.0] + [0.0] * 8, dtype=np.float64),
        angular_velocity=Vector3(x=0.0, y=0.0, z=0.0),
        angular_velocity_covariance=np.zeros(9, dtype=np.float64),
        linear_acceleration=Vector3(x=0.0, y=0.0, z=float(g_norm)),
        linear_acceleration_covariance=np.zeros(9, dtype=np.float64),
    )


def _make_u8_multiarray(
    ts: object,
    values: np.ndarray,
    *,
    dim_labels: list[str] | None = None,
    dim_sizes: list[int] | None = None,
) -> object:
    MultiArrayDimension = ts.types["std_msgs/msg/MultiArrayDimension"]
    MultiArrayLayout = ts.types["std_msgs/msg/MultiArrayLayout"]
    UInt8MultiArray = ts.types["std_msgs/msg/UInt8MultiArray"]
    arr = np.asarray(values, dtype=np.uint8).reshape(-1)
    if dim_labels is None or dim_sizes is None:
        n = int(arr.size)
        dim = [MultiArrayDimension(label="points", size=n, stride=n)]
    else:
        if len(dim_labels) != len(dim_sizes):
            raise ValueError("dim_labels and dim_sizes must have same length")
        dim: list[object] = []
        running_stride = 1
        for size in reversed(dim_sizes):
            running_stride *= int(size)
        for i, (label, size) in enumerate(zip(dim_labels, dim_sizes)):
            stride = 1
            for s in dim_sizes[i:]:
                stride *= int(s)
            dim.append(MultiArrayDimension(label=str(label), size=int(size), stride=int(stride)))
    layout = MultiArrayLayout(dim=dim, data_offset=0)
    return UInt8MultiArray(layout=layout, data=arr)


def _make_bool(
    ts: object,
    value: bool,
) -> object:
    Bool = ts.types["std_msgs/msg/Bool"]
    return Bool(data=bool(value))


def write_lidardustx_frames_to_rosbag2(
    frames: list[FrameRef],
    out_dir: Path,
    *,
    points_loader: Callable[[FrameRef], np.ndarray],
    labels_loader: Callable[[FrameRef], np.ndarray] | None = None,
    dust_flag_loader: Callable[[FrameRef], bool] | None = None,
    dust_mask_loader: Callable[[FrameRef], np.ndarray] | None = None,
    lidar_topic: str = "/ouster/points",
    imu_topic: str = "/ouster/imu",
    labels_topic: str = "/ouster/labels",
    dust_flag_topic: str = "/ouster/has_dust",
    dust_mask_topic: str = "/ouster/dust_mask_2d",
    frame_id_lidar: str = "ouster",
    frame_id_imu: str = "imu",
    imu_hz: float = 400.0,
    lidar_period_s: float = 0.1,
    g_norm: float = 9.80511,
    bag_name: str | None = None,
) -> Path:
    """
    Write a rosbag2 folder (metadata.yaml + *.db3) from FrameRef list.

    points_loader: maps each FrameRef to (N,4) x,y,z,intensity.
    IMU messages are **synthetic** (static gravity, zero gyro) for pipeline smoke tests only.
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    name = bag_name or "lidardustx_superodom"
    bag_path = out_dir / name

    ts = get_typestore(Stores.ROS2_HUMBLE)
    writer = Writer(bag_path, version=9)
    writer.open()
    conn_lidar = writer.add_connection(lidar_topic, "sensor_msgs/msg/PointCloud2", typestore=ts)
    conn_imu = writer.add_connection(imu_topic, "sensor_msgs/msg/Imu", typestore=ts)
    conn_labels = None
    if labels_loader is not None:
        conn_labels = writer.add_connection(labels_topic, "std_msgs/msg/UInt8MultiArray", typestore=ts)
    conn_dust_flag = None
    if dust_flag_loader is not None:
        conn_dust_flag = writer.add_connection(dust_flag_topic, "std_msgs/msg/Bool", typestore=ts)
    conn_dust_mask = None
    if dust_mask_loader is not None:
        conn_dust_mask = writer.add_connection(dust_mask_topic, "std_msgs/msg/UInt8MultiArray", typestore=ts)

    t0_ns = 1_000_000_000  # 1.0 s wall offset for readability
    imu_dt_ns = int(1e9 / imu_hz)
    margin_ns = int(0.25 * 1e9)

    for fi, fr in enumerate(frames):
        t_lidar_start_ns = t0_ns + int(fi * lidar_period_s * 1e9)
        t_lidar_end_ns = t_lidar_start_ns + int(lidar_period_s * 1e9)
        pts = points_loader(fr)
        blob = points_numpy_to_ouster_blob(pts)
        sec, nsec = divmod(t_lidar_start_ns, 1_000_000_000)
        pc2 = _make_pointcloud2(ts, int(sec), int(nsec), frame_id_lidar, blob, pts.shape[0])
        raw_pc = ts.serialize_cdr(pc2, "sensor_msgs/msg/PointCloud2")
        writer.write(conn_lidar, t_lidar_start_ns, raw_pc)
        if labels_loader is not None and conn_labels is not None:
            labels = np.asarray(labels_loader(fr), dtype=np.uint8).reshape(-1)
            label_msg = _make_u8_multiarray(ts, labels)
            raw_labels = ts.serialize_cdr(label_msg, "std_msgs/msg/UInt8MultiArray")
            writer.write(conn_labels, t_lidar_start_ns, raw_labels)
        if dust_flag_loader is not None and conn_dust_flag is not None:
            has_dust_msg = _make_bool(ts, dust_flag_loader(fr))
            raw_dust_flag = ts.serialize_cdr(has_dust_msg, "std_msgs/msg/Bool")
            writer.write(conn_dust_flag, t_lidar_start_ns, raw_dust_flag)
        if dust_mask_loader is not None and conn_dust_mask is not None:
            dust_mask = np.asarray(dust_mask_loader(fr), dtype=np.uint8)
            if dust_mask.ndim != 2:
                raise ValueError("dust_mask_loader must return a 2D uint8 array")
            h, w = dust_mask.shape
            dust_mask_msg = _make_u8_multiarray(
                ts,
                dust_mask.reshape(-1),
                dim_labels=["height", "width"],
                dim_sizes=[int(h), int(w)],
            )
            raw_dust_mask = ts.serialize_cdr(dust_mask_msg, "std_msgs/msg/UInt8MultiArray")
            writer.write(conn_dust_mask, t_lidar_start_ns, raw_dust_mask)

        imu_start = t_lidar_start_ns - margin_ns
        imu_end = t_lidar_end_ns + margin_ns
        t = imu_start
        while t <= imu_end:
            sec, rem = divmod(t, 1_000_000_000)
            imu = _make_imu(ts, int(sec), int(rem), frame_id_imu, g_norm=g_norm)
            raw_imu = ts.serialize_cdr(imu, "sensor_msgs/msg/Imu")
            writer.write(conn_imu, int(t), raw_imu)
            t += imu_dt_ns

    writer.close()
    return bag_path
