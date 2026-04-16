#!/usr/bin/env python3

import argparse
import os
import shutil
import subprocess
import time
from collections import deque
from pathlib import Path

import cv2
import imageio.v2 as imageio
import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from nav_msgs.msg import Odometry
from numpy.lib.recfunctions import structured_to_unstructured
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2

from visualizers.utils import quaternion_to_rotation_matrix


class SuperOdomVideoExporter(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("superodom_video_exporter")
        self.args = args
        self.output_path = Path(args.output).expanduser()
        self.gif_output_path = self.output_path.with_suffix(".gif")
        self.output_path.parent.mkdir(parents=True, exist_ok=True)

        self.writer = self._create_writer()
        self.current_pose = np.eye(4, dtype=np.float32)
        self.pose_ready = False
        self.trajectory = []
        self.last_uncertainty = None
        self.last_pointcloud_wall_time = None
        self.frames_written = 0
        self.start_ros_time = None
        self.last_ros_time = None
        self.frame_period = 1.0 / max(float(args.fps), 1e-6)
        self.next_frame_ros_time = None
        self.frame_history = deque()
        self.accumulated_points = np.empty((0, 3), dtype=np.float32)
        self.accumulated_colors = np.empty((0, 3), dtype=np.uint8)
        self.fixed_view_center = None
        self.seen_pointcloud = False
        self.seen_rosbag_player = False
        self.shutdown_started = False
        self.fixed_view_span = np.array(
            [self.args.view_size, self.args.view_size],
            dtype=np.float32,
        )

        self.create_subscription(
            Odometry,
            args.odom_topic,
            self.odometry_callback,
            10,
        )
        self.create_subscription(
            PointCloud2,
            args.pointcloud_topic,
            self.pointcloud_callback,
            10,
        )

        self.create_timer(1.0, self.check_completion)

        self.get_logger().info(
            "Video export started: "
            f"pointcloud_topic={args.pointcloud_topic}, "
            f"odom_topic={args.odom_topic}, "
            f"output={self.output_path}, fps={args.fps}, "
            f"downsample={args.downsample}, max_points={args.max_points}, "
            f"finish_on_bag_complete={args.finish_on_bag_complete}, "
            f"idle_timeout={args.idle_timeout}"
        )

    def _create_writer(self) -> cv2.VideoWriter:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(
            str(self.output_path),
            fourcc,
            float(self.args.fps),
            (self.args.width, self.args.height),
        )
        if not writer.isOpened():
            raise RuntimeError(f"failed to open video writer for {self.output_path}")
        return writer

    def odometry_callback(self, msg: Odometry) -> None:
        ros_time = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        self._update_ros_time(ros_time)

        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        quat = [orientation.w, orientation.x, orientation.y, orientation.z]
        rotation = quaternion_to_rotation_matrix(quat)

        pose = np.eye(4, dtype=np.float32)
        pose[:3, :3] = rotation
        pose[0, 3] = position.x
        pose[1, 3] = position.y
        pose[2, 3] = position.z
        self.current_pose = pose
        self.pose_ready = True

        position_vec = pose[:3, 3].copy()
        if not self.trajectory or np.linalg.norm(position_vec - self.trajectory[-1]) > 1e-4:
            self.trajectory.append(position_vec)

        if self.fixed_view_center is None:
            self.fixed_view_center = position_vec[:2].copy()

        self._emit_due_frames(ros_time)

    def pointcloud_callback(self, msg: PointCloud2) -> None:
        self.seen_pointcloud = True
        self.last_pointcloud_wall_time = time.time()
        ros_time = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        self._update_ros_time(ros_time)

        points = pc2.read_points(msg, field_names=["x", "y", "z"], skip_nans=True)
        points = structured_to_unstructured(points).astype(np.float32, copy=False)
        if points.size == 0:
            return

        points = self._downsample(points)
        if self.pose_ready:
            points = self._transform_points(points, self.current_pose)

        if self.fixed_view_center is None:
            self.fixed_view_center = np.mean(points[:, :2], axis=0).astype(np.float32)

        colors = self._colorize(points[:, 2])
        self._accumulate(points, colors)

        self._emit_due_frames(ros_time)

    def _update_ros_time(self, ros_time: float) -> None:
        if self.start_ros_time is None:
            self.start_ros_time = ros_time
        self.last_ros_time = ros_time

    def _emit_due_frames(self, ros_time: float) -> None:
        if self.writer is None:
            return
        if len(self.accumulated_points) == 0:
            return
        if self.next_frame_ros_time is None:
            self.next_frame_ros_time = ros_time

        epsilon = 1e-9
        while self.next_frame_ros_time <= (ros_time + epsilon):
            frame = self._render_frame()
            self.writer.write(frame)
            self.frames_written += 1
            self.next_frame_ros_time += self.frame_period

            if self.frames_written % 25 == 0:
                self.get_logger().info(
                    f"video frames={self.frames_written}, "
                    f"accumulated_points={len(self.accumulated_points)}, "
                    f"trajectory_points={len(self.trajectory)}"
                )

    def _downsample(self, points: np.ndarray) -> np.ndarray:
        if not 0.0 < self.args.downsample <= 1.0:
            return points
        if self.args.downsample == 1.0 or len(points) <= 1:
            return points
        keep = max(1, int(len(points) * self.args.downsample))
        indices = np.linspace(0, len(points) - 1, keep, dtype=np.int32)
        return points[indices]

    def _transform_points(self, points: np.ndarray, pose: np.ndarray) -> np.ndarray:
        rotation = pose[:3, :3]
        translation = pose[:3, 3]
        return (points @ rotation.T) + translation

    def _colorize(self, z_values: np.ndarray) -> np.ndarray:
        z_min = float(np.min(z_values))
        z_max = float(np.max(z_values))
        z_range = z_max - z_min if z_max > z_min else 1.0
        normalized = ((z_values - z_min) / z_range * 255.0).astype(np.uint8)
        bgr = cv2.applyColorMap(normalized.reshape(-1, 1), cv2.COLORMAP_TURBO)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).reshape(-1, 3)

    def _accumulate(self, points: np.ndarray, colors: np.ndarray) -> None:
        self.frame_history.append((points, colors))

        total_points = sum(len(chunk[0]) for chunk in self.frame_history)
        while total_points > self.args.max_points and self.frame_history:
            old_points, _ = self.frame_history.popleft()
            total_points -= len(old_points)

        if self.frame_history:
            self.accumulated_points = np.concatenate([chunk[0] for chunk in self.frame_history], axis=0)
            self.accumulated_colors = np.concatenate([chunk[1] for chunk in self.frame_history], axis=0)
        else:
            self.accumulated_points = np.empty((0, 3), dtype=np.float32)
            self.accumulated_colors = np.empty((0, 3), dtype=np.uint8)

    def _render_frame(self) -> np.ndarray:
        canvas = np.full((self.args.height, self.args.width, 3), 14, dtype=np.uint8)

        header_height = 100
        left_margin = 20
        panel_height = self.args.height - header_height - 20
        panel_width = self.args.width - left_margin * 2
        topdown_rect = (left_margin, header_height, panel_width, panel_height)

        self._draw_panel(canvas, topdown_rect, mode="topdown")
        self._draw_header(canvas)

        return canvas

    def _draw_panel(self, canvas: np.ndarray, rect: tuple[int, int, int, int], mode: str) -> None:
        x, y, w, h = rect
        cv2.rectangle(canvas, (x, y), (x + w, y + h), (36, 36, 36), thickness=1)
        canvas[y : y + h, x : x + w] = (22, 22, 22)

        if len(self.accumulated_points) == 0:
            cv2.putText(
                canvas,
                "waiting for point clouds",
                (x + 20, y + 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (220, 220, 220),
                2,
                cv2.LINE_AA,
            )
            return

        if mode == "topdown":
            coords = self.accumulated_points[:, [0, 1]]
            traj = np.asarray(self.trajectory, dtype=np.float32)[:, [0, 1]] if self.trajectory else np.empty((0, 2), dtype=np.float32)
            title = "Fixed Top-Down (X/Y)"
        else:
            coords = self.accumulated_points[:, [0, 2]]
            traj = np.asarray(self.trajectory, dtype=np.float32)[:, [0, 2]] if self.trajectory else np.empty((0, 2), dtype=np.float32)
            title = "Side (X/Z)"

        if mode == "topdown":
            center = self.fixed_view_center
            if center is None:
                center = np.zeros(2, dtype=np.float32)
            span = self.fixed_view_span
        else:
            combined = coords
            if len(traj) > 0:
                combined = np.vstack([combined, traj])
            min_xy = np.min(combined, axis=0)
            max_xy = np.max(combined, axis=0)
            span = np.maximum(max_xy - min_xy, 1e-3)
            span *= 1.08
            center = (min_xy + max_xy) / 2.0

        proj_points = self._project_points(coords, center, span, w, h)
        proj_traj = self._project_points(traj, center, span, w, h) if len(traj) > 0 else np.empty((0, 2), dtype=np.int32)

        valid = (
            (proj_points[:, 0] >= 0) & (proj_points[:, 0] < w) &
            (proj_points[:, 1] >= 0) & (proj_points[:, 1] < h)
        )
        panel = canvas[y : y + h, x : x + w]
        if mode == "topdown":
            self._draw_topdown_grid(panel, center, span)
        panel[proj_points[valid, 1], proj_points[valid, 0]] = self.accumulated_colors[valid][:, ::-1]

        if len(proj_traj) > 1:
            cv2.polylines(panel, [proj_traj.reshape(-1, 1, 2)], False, (60, 210, 255), 2, cv2.LINE_AA)
            cv2.circle(panel, tuple(proj_traj[-1]), 5, (0, 255, 255), -1, cv2.LINE_AA)

        cv2.putText(panel, title, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (235, 235, 235), 2, cv2.LINE_AA)
        if mode == "topdown":
            center_text = f"center=({center[0]:0.1f}, {center[1]:0.1f})m span={span[0]:0.1f}m"
            cv2.putText(panel, center_text, (12, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 180, 180), 1, cv2.LINE_AA)

    def _draw_topdown_grid(
        self,
        panel: np.ndarray,
        center: np.ndarray,
        span: np.ndarray,
    ) -> None:
        grid_step = self._choose_grid_step(float(max(span[0], span[1])))
        x_start = np.floor((center[0] - span[0] * 0.5) / grid_step) * grid_step
        x_end = center[0] + span[0] * 0.5
        y_start = np.floor((center[1] - span[1] * 0.5) / grid_step) * grid_step
        y_end = center[1] + span[1] * 0.5

        x_value = x_start
        while x_value <= x_end:
            line = self._project_points(
                np.array([[x_value, center[1] - span[1] * 0.5], [x_value, center[1] + span[1] * 0.5]], dtype=np.float32),
                center,
                span,
                panel.shape[1],
                panel.shape[0],
            )
            cv2.line(panel, tuple(line[0]), tuple(line[1]), (36, 36, 36), 1, cv2.LINE_AA)
            x_value += grid_step

        y_value = y_start
        while y_value <= y_end:
            line = self._project_points(
                np.array([[center[0] - span[0] * 0.5, y_value], [center[0] + span[0] * 0.5, y_value]], dtype=np.float32),
                center,
                span,
                panel.shape[1],
                panel.shape[0],
            )
            cv2.line(panel, tuple(line[0]), tuple(line[1]), (36, 36, 36), 1, cv2.LINE_AA)
            y_value += grid_step

        axes = self._project_points(
            np.array(
                [
                    [0.0, center[1] - span[1] * 0.5],
                    [0.0, center[1] + span[1] * 0.5],
                    [center[0] - span[0] * 0.5, 0.0],
                    [center[0] + span[0] * 0.5, 0.0],
                ],
                dtype=np.float32,
            ),
            center,
            span,
            panel.shape[1],
            panel.shape[0],
        )
        cv2.line(panel, tuple(axes[0]), tuple(axes[1]), (64, 64, 64), 1, cv2.LINE_AA)
        cv2.line(panel, tuple(axes[2]), tuple(axes[3]), (64, 64, 64), 1, cv2.LINE_AA)

    def _choose_grid_step(self, span: float) -> float:
        target_cells = 8.0
        raw_step = max(span / target_cells, 1.0)
        magnitude = 10.0 ** np.floor(np.log10(raw_step))
        normalized = raw_step / magnitude
        if normalized <= 1.0:
            step = 1.0
        elif normalized <= 2.0:
            step = 2.0
        elif normalized <= 5.0:
            step = 5.0
        else:
            step = 10.0
        return float(step * magnitude)

    def _project_points(
        self,
        coords: np.ndarray,
        center: np.ndarray,
        span: np.ndarray,
        width: int,
        height: int,
    ) -> np.ndarray:
        if len(coords) == 0:
            return np.empty((0, 2), dtype=np.int32)

        normalized = (coords - center) / span
        px = ((normalized[:, 0] + 0.5) * (width - 1)).astype(np.int32)
        py = ((0.5 - normalized[:, 1]) * (height - 1)).astype(np.int32)
        return np.column_stack([px, py])

    def _draw_header(self, canvas: np.ndarray) -> None:
        cv2.putText(
            canvas,
            "SuperOdometry Video Export",
            (20, 38),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.1,
            (240, 240, 240),
            2,
            cv2.LINE_AA,
        )

        elapsed = 0.0
        if self.start_ros_time is not None and self.last_ros_time is not None:
            elapsed = max(0.0, self.last_ros_time - self.start_ros_time)

        pose = self.current_pose[:3, 3]
        lines = [
            f"frames: {self.frames_written}",
            f"ros elapsed: {elapsed:0.1f}s",
            f"accumulated points: {len(self.accumulated_points)}",
            f"trajectory points: {len(self.trajectory)}",
            f"top-down span: {self.fixed_view_span[0]:0.1f}m",
            f"current pose xyz: ({pose[0]:0.2f}, {pose[1]:0.2f}, {pose[2]:0.2f})",
            f"output: {self.output_path.name}",
        ]

        for index, line in enumerate(lines):
            cv2.putText(
                canvas,
                line,
                (20, 70 + index * 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (200, 200, 200),
                1,
                cv2.LINE_AA,
            )

    def check_completion(self) -> None:
        if self.shutdown_started or self.writer is None:
            return

        rosbag_player_active = self._is_rosbag_player_active()
        if rosbag_player_active:
            self.seen_rosbag_player = True

        if (
            self.args.finish_on_bag_complete
            and self.seen_pointcloud
            and self.seen_rosbag_player
            and not rosbag_player_active
        ):
            if self.last_ros_time is not None:
                self._emit_due_frames(self.last_ros_time)
            self.get_logger().info(
                "rosbag2_player is no longer running, finishing video export"
            )
            self.shutdown_and_exit()
            return

        if self.args.idle_timeout <= 0.0 or self.last_pointcloud_wall_time is None:
            return

        idle_seconds = time.time() - self.last_pointcloud_wall_time
        if idle_seconds >= self.args.idle_timeout:
            self.get_logger().info(
                f"no point clouds for {idle_seconds:0.1f}s, finishing video export"
            )
            self.shutdown_and_exit()

    def _is_rosbag_player_active(self) -> bool:
        for node_name, node_namespace in self.get_node_names_and_namespaces():
            if node_name != "rosbag2_player":
                continue
            return True
        return False

    def shutdown_and_exit(self) -> None:
        if self.shutdown_started:
            return
        self.shutdown_started = True

        if self.writer is not None:
            self.writer.release()
            self.writer = None

        self._export_short_gif()

        self.get_logger().info(
            f"saved {self.frames_written} frames to {self.output_path}"
        )
        self.destroy_node()
        rclpy.shutdown()

    def _export_short_gif(self) -> None:
        if self.frames_written == 0 or not self.output_path.exists():
            return

        scale_width = max(16, int(self.args.gif_width))
        gif_fps = max(1.0, float(self.args.gif_fps))
        gif_speedup = max(1.0, float(self.args.gif_speedup))
        ffmpeg = shutil.which("ffmpeg")

        if ffmpeg is not None:
            self._export_short_gif_with_ffmpeg(ffmpeg, scale_width, gif_fps, gif_speedup)
            return

        self._export_short_gif_with_python(scale_width, gif_fps, gif_speedup)

    def _export_short_gif_with_ffmpeg(
        self,
        ffmpeg: str,
        scale_width: int,
        gif_fps: float,
        gif_speedup: float,
    ) -> None:
        palette_path = self.output_path.with_suffix(".gif.palette.png")
        filter_chain = (
            f"fps={gif_fps},"
            f"scale={scale_width}:-1:flags=lanczos,"
            f"setpts=PTS/{gif_speedup}"
        )

        palette_cmd = [
            ffmpeg,
            "-y",
            "-i",
            str(self.output_path),
            "-vf",
            f"{filter_chain},palettegen",
            str(palette_path),
        ]
        gif_cmd = [
            ffmpeg,
            "-y",
            "-i",
            str(self.output_path),
            "-i",
            str(palette_path),
            "-lavfi",
            f"{filter_chain} [x]; [x][1:v] paletteuse",
            "-loop",
            "0",
            str(self.gif_output_path),
        ]

        try:
            subprocess.run(
                palette_cmd,
                check=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            subprocess.run(
                gif_cmd,
                check=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self.get_logger().info(
                "saved shortened GIF to "
                f"{self.gif_output_path} "
                f"(fps={gif_fps}, width={scale_width}, speedup={gif_speedup})"
            )
        except subprocess.CalledProcessError as exc:
            error_output = exc.stderr.strip() or exc.stdout.strip() or str(exc)
            self.get_logger().warning(f"failed to export GIF: {error_output}")
        finally:
            if palette_path.exists():
                palette_path.unlink()

    def _export_short_gif_with_python(
        self,
        scale_width: int,
        gif_fps: float,
        gif_speedup: float,
    ) -> None:
        capture = cv2.VideoCapture(str(self.output_path))
        if not capture.isOpened():
            self.get_logger().warning("failed to open MP4 for GIF export")
            return

        input_fps = capture.get(cv2.CAP_PROP_FPS)
        if input_fps <= 0:
            input_fps = float(self.args.fps)

        frame_step = max(1, int(round((input_fps * gif_speedup) / gif_fps)))
        frames = []
        frame_index = 0

        try:
            while True:
                ok, frame = capture.read()
                if not ok:
                    break

                if frame_index % frame_step == 0:
                    height, width = frame.shape[:2]
                    scale = scale_width / float(width)
                    scaled_height = max(1, int(round(height * scale)))
                    resized = cv2.resize(
                        frame,
                        (scale_width, scaled_height),
                        interpolation=cv2.INTER_AREA,
                    )
                    frames.append(cv2.cvtColor(resized, cv2.COLOR_BGR2RGB))
                frame_index += 1
        finally:
            capture.release()

        if not frames:
            self.get_logger().warning("no frames selected for GIF export")
            return

        duration_ms = max(1, int(round(1000.0 / gif_fps)))
        try:
            imageio.mimsave(
                self.gif_output_path,
                frames,
                format="GIF",
                duration=duration_ms / 1000.0,
                loop=0,
            )
            self.get_logger().info(
                "saved shortened GIF to "
                f"{self.gif_output_path} "
                f"(fps={gif_fps}, width={scale_width}, speedup={gif_speedup}, python-fallback)"
            )
        except Exception as exc:
            self.get_logger().warning(f"failed to export GIF with python fallback: {exc}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Subscribe to SuperOdometry outputs and write an MP4 video."
    )
    parser.add_argument(
        "--pointcloud-topic",
        default=os.environ.get("EXPORT_POINTCLOUD_TOPIC", "/registered_scan"),
        help="PointCloud2 topic to visualize.",
    )
    parser.add_argument(
        "--odom-topic",
        default=os.environ.get("EXPORT_ODOM_TOPIC", "/laser_odometry"),
        help="Odometry topic to visualize.",
    )
    parser.add_argument(
        "--output",
        default=os.environ.get("EXPORT_OUTPUT", "/root/data/videos/superodom_export.mp4"),
        help="Output MP4 path.",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=float(os.environ.get("EXPORT_FPS", "10.0")),
        help="Output video FPS.",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=int(os.environ.get("EXPORT_WIDTH", "1920")),
        help="Output video width.",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=int(os.environ.get("EXPORT_HEIGHT", "1080")),
        help="Output video height.",
    )
    parser.add_argument(
        "--downsample",
        type=float,
        default=float(os.environ.get("EXPORT_DOWNSAMPLE", "0.05")),
        help="Fraction of points to keep from each cloud.",
    )
    parser.add_argument(
        "--max-points",
        type=int,
        default=int(os.environ.get("EXPORT_MAX_POINTS", "250000")),
        help="Maximum accumulated points retained in memory for drawing.",
    )
    parser.add_argument(
        "--view-size",
        type=float,
        default=float(os.environ.get("EXPORT_VIEW_SIZE", "80.0")),
        help="Fixed top-down view size in meters.",
    )
    parser.add_argument(
        "--idle-timeout",
        type=float,
        default=float(os.environ.get("EXPORT_IDLE_TIMEOUT", "0.0")),
        help="Fallback stop after this many seconds without a point cloud. Set 0 to disable.",
    )
    parser.add_argument(
        "--finish-on-bag-complete",
        action=argparse.BooleanOptionalAction,
        default=os.environ.get("EXPORT_FINISH_ON_BAG_COMPLETE", "1").strip().lower() not in {"0", "false", "no", "off"},
        help="Finish automatically when the rosbag2 player node exits after playback has started.",
    )
    parser.add_argument(
        "--gif-fps",
        type=float,
        default=float(os.environ.get("EXPORT_GIF_FPS", "6.0")),
        help="FPS for the shortened GIF export.",
    )
    parser.add_argument(
        "--gif-width",
        type=int,
        default=int(os.environ.get("EXPORT_GIF_WIDTH", "640")),
        help="Output width for the shortened GIF export.",
    )
    parser.add_argument(
        "--gif-speedup",
        type=float,
        default=float(os.environ.get("EXPORT_GIF_SPEEDUP", "4.0")),
        help="Playback speed multiplier for the shortened GIF export.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = SuperOdomVideoExporter(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("interrupted, closing video writer")
        node.shutdown_and_exit()


if __name__ == "__main__":
    main()
