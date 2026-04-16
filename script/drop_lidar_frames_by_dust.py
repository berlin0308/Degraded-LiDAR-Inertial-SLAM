#!/usr/bin/env python3

import argparse
import csv
import os
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


COMPARATORS = {
    "gt": lambda value, threshold: value > threshold,
    "ge": lambda value, threshold: value >= threshold,
    "lt": lambda value, threshold: value < threshold,
    "le": lambda value, threshold: value <= threshold,
    "eq": lambda value, threshold: value == threshold,
    "ne": lambda value, threshold: value != threshold,
}


@dataclass(frozen=True)
class DustFrameStat:
    frame_index: int
    frame_stem: str
    metric_name: str
    metric_value: float
    total_points: int | None
    dust_points: int | None
    dust_ratio: float | None
    has_dust: int | None


@dataclass(frozen=True)
class TimelineSummary:
    total_frames: int
    total_dropped_frames: int
    longest_drop_interval: int
    average_drop_interval: float
    drop_run_count: int


def _env_or_default(name: str, default: str) -> str:
    return os.environ.get(name, default)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Relay LiDAR frames, dropping them when a dust metric exceeds a threshold."
    )
    parser.add_argument(
        "--input-topic",
        default=_env_or_default("LIDAR_INPUT_TOPIC", "/velodyne_points"),
        help="Input PointCloud2 topic.",
    )
    parser.add_argument(
        "--output-topic",
        default=_env_or_default("LIDAR_OUTPUT_TOPIC", "/velodyne_points_dropped"),
        help="Output PointCloud2 topic.",
    )
    parser.add_argument(
        "--csv",
        default=_env_or_default("DUST_STATS_CSV", "/root/data/ls64_000_500_dusk_stats.csv"),
        help="CSV file with one dust-stats row per LiDAR frame.",
    )
    parser.add_argument(
        "--metric",
        default=_env_or_default("DUST_DROP_METRIC", "dust_ratio"),
        help="Numeric CSV column used for the drop decision.",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=float(_env_or_default("DUST_DROP_THRESHOLD", "0.3")),
        help="Drop a frame when the selected metric is above this threshold.",
    )
    parser.add_argument(
        "--comparison",
        choices=sorted(COMPARATORS.keys()),
        default=_env_or_default("DUST_DROP_COMPARISON", "gt"),
        help="Comparison to apply between metric and threshold.",
    )
    parser.add_argument(
        "--frame-offset",
        type=int,
        default=int(_env_or_default("DUST_FRAME_OFFSET", "0")),
        help="Offset added to the incoming 0-based frame counter before CSV lookup.",
    )
    parser.add_argument(
        "--missing-policy",
        choices=["forward", "drop"],
        default=_env_or_default("DUST_MISSING_POLICY", "forward"),
        help="Behavior when there is no matching CSV row or metric value.",
    )
    parser.add_argument(
        "--stats-period",
        type=float,
        default=float(_env_or_default("DUST_STATS_PERIOD", "5.0")),
        help="Seconds between periodic relay stats logs.",
    )
    parser.add_argument(
        "--timeline-output",
        default=_env_or_default("DUST_TIMELINE_OUTPUT", ""),
        help="Optional PNG output path for the frame-dropping timeline. Defaults next to the CSV.",
    )
    return parser.parse_args()


class DustAwareLidarDropRelay(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("dust_aware_lidar_drop_relay")
        self.args = args
        self.publisher = self.create_publisher(PointCloud2, args.output_topic, 10)
        self.subscription = self.create_subscription(
            PointCloud2,
            args.input_topic,
            self.callback,
            10,
        )
        self.compare = COMPARATORS[args.comparison]
        self.stats_by_frame = self._load_stats(Path(args.csv), args.metric)
        self.timeline_output_path = self._timeline_output_path(Path(args.csv))
        self._write_timeline_png()

        self.received_count = 0
        self.forwarded_count = 0
        self.dropped_count = 0
        self.threshold_dropped_count = 0
        self.missing_stats_count = 0

        self.create_timer(args.stats_period, self.print_stats)
        self.get_logger().info(
            "Dust-aware LiDAR relay started: "
            f"input={args.input_topic}, output={args.output_topic}, "
            f"csv={args.csv}, metric={args.metric}, "
            f"comparison={args.comparison}, threshold={args.threshold}, "
            f"frame_offset={args.frame_offset}, missing_policy={args.missing_policy}, "
            f"stats_rows={len(self.stats_by_frame)}, "
            f"timeline_png={self.timeline_output_path}"
        )

    def _load_stats(self, csv_path: Path, metric_name: str) -> dict[int, DustFrameStat]:
        if not csv_path.exists():
            raise FileNotFoundError(f"dust stats CSV does not exist: {csv_path}")

        with csv_path.open(newline="") as handle:
            reader = csv.DictReader(handle)
            if reader.fieldnames is None:
                raise RuntimeError(f"CSV has no header: {csv_path}")
            if metric_name not in reader.fieldnames:
                raise RuntimeError(
                    f"metric '{metric_name}' not found in CSV columns: {reader.fieldnames}"
                )

            stats_by_frame: dict[int, DustFrameStat] = {}
            for row_number, row in enumerate(reader):
                frame_index = self._parse_int(row.get("frame_index"), fallback=row_number)
                metric_value = self._parse_float(row.get(metric_name))
                if metric_value is None:
                    continue
                stats_by_frame[frame_index] = DustFrameStat(
                    frame_index=frame_index,
                    frame_stem=row.get("frame_stem", ""),
                    metric_name=metric_name,
                    metric_value=metric_value,
                    total_points=self._parse_int(row.get("total_points")),
                    dust_points=self._parse_int(row.get("dust_points")),
                    dust_ratio=self._parse_float(row.get("dust_ratio")),
                    has_dust=self._parse_int(row.get("has_dust")),
                )

        if not stats_by_frame:
            raise RuntimeError(
                f"CSV {csv_path} did not yield any numeric values for metric '{metric_name}'"
            )

        matching_rows = sum(
            1 for stat in stats_by_frame.values()
            if self.compare_value(stat.metric_value, self.args.threshold)
        )
        self.get_logger().info(
            "Loaded dust stats: "
            f"frames={len(stats_by_frame)}, "
            f"metric={metric_name}, threshold_matches={matching_rows}"
        )
        return stats_by_frame

    def _timeline_output_path(self, csv_path: Path) -> Path:
        if self.args.timeline_output.strip():
            return Path(self.args.timeline_output).expanduser()

        threshold_tag = self._format_filename_value(self.args.threshold)
        metric_tag = self._format_filename_value(self.args.metric)
        comparison_tag = self._format_filename_value(self.args.comparison)
        filename = (
            f"{csv_path.stem}_{metric_tag}_{comparison_tag}_"
            f"threshold_{threshold_tag}_timeline.png"
        )
        return Path("/root/data/videos") / filename

    @staticmethod
    def _format_filename_value(value: object) -> str:
        text = str(value).strip().replace(" ", "_")
        sanitized = []
        for char in text:
            if char.isalnum():
                sanitized.append(char)
            elif char == ".":
                sanitized.append("p")
            elif char == "-":
                sanitized.append("m")
            else:
                sanitized.append("_")
        return "".join(sanitized).strip("_") or "value"

    def _write_timeline_png(self) -> None:
        ordered_stats = [self.stats_by_frame[index] for index in sorted(self.stats_by_frame)]
        if not ordered_stats:
            return

        drop_flags = [
            self.compare_value(stat.metric_value, self.args.threshold)
            for stat in ordered_stats
        ]
        summary = self._build_timeline_summary(ordered_stats, drop_flags)

        columns = min(max(summary.total_frames, 1), 250)
        rows = int(np.ceil(summary.total_frames / float(columns)))
        cell_width = 5
        cell_height = 18
        row_gap = 8
        side_margin = 40
        top_margin = 170
        bottom_margin = 40
        legend_height = 32
        timeline_width = columns * cell_width
        timeline_height = rows * cell_height + max(0, rows - 1) * row_gap
        image_width = max(900, timeline_width + side_margin * 2)
        image_height = top_margin + legend_height + 24 + timeline_height + bottom_margin

        canvas = np.full((image_height, image_width, 3), 248, dtype=np.uint8)
        title_color = (24, 24, 24)
        text_color = (55, 55, 55)
        keep_color = (105, 179, 76)
        drop_color = (56, 56, 220)
        missing_color = (170, 170, 170)
        border_color = (205, 205, 205)

        cv2.putText(
            canvas,
            "Dust-Aware Frame Dropping Timeline",
            (side_margin, 36),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.95,
            title_color,
            2,
            cv2.LINE_AA,
        )
        subtitle = (
            f"metric={self.args.metric}  comparison={self.args.comparison}  "
            f"threshold={self.args.threshold}  frame_offset={self.args.frame_offset}"
        )
        cv2.putText(
            canvas,
            subtitle,
            (side_margin, 66),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            text_color,
            1,
            cv2.LINE_AA,
        )

        summary_lines = [
            f"total frames: {summary.total_frames}",
            f"total dropped frames: {summary.total_dropped_frames}",
            f"longest dropping interval: {summary.longest_drop_interval} frames",
            f"average dropping interval: {summary.average_drop_interval:.2f} frames",
            f"drop intervals: {summary.drop_run_count}",
            f"timeline png: {self.timeline_output_path.name}",
        ]
        for index, line in enumerate(summary_lines):
            cv2.putText(
                canvas,
                line,
                (side_margin, 92 + index * 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                text_color,
                1,
                cv2.LINE_AA,
            )

        legend_y = top_margin - 28
        legends = [
            ("kept", keep_color),
            ("dropped", drop_color),
            ("missing", missing_color),
        ]
        legend_x = side_margin
        for label, color in legends:
            cv2.rectangle(canvas, (legend_x, legend_y - 12), (legend_x + 18, legend_y + 2), color, -1)
            cv2.rectangle(canvas, (legend_x, legend_y - 12), (legend_x + 18, legend_y + 2), border_color, 1)
            cv2.putText(
                canvas,
                label,
                (legend_x + 28, legend_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                text_color,
                1,
                cv2.LINE_AA,
            )
            legend_x += 130

        timeline_x0 = side_margin
        timeline_y0 = top_margin + 28
        for ordered_index, stat in enumerate(ordered_stats):
            row = ordered_index // columns
            col = ordered_index % columns
            x0 = timeline_x0 + col * cell_width
            y0 = timeline_y0 + row * (cell_height + row_gap)
            color = drop_color if drop_flags[ordered_index] else keep_color
            cv2.rectangle(canvas, (x0, y0), (x0 + cell_width - 1, y0 + cell_height - 1), color, -1)

            if col == 0:
                row_start_index = ordered_index
                row_end_index = min(len(ordered_stats) - 1, ordered_index + columns - 1)
                row_label = (
                    f"{ordered_stats[row_start_index].frame_index}"
                    f"-{ordered_stats[row_end_index].frame_index}"
                )
                cv2.putText(
                    canvas,
                    row_label,
                    (8, y0 + cell_height - 4),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.4,
                    text_color,
                    1,
                    cv2.LINE_AA,
                )

        cv2.rectangle(
            canvas,
            (timeline_x0 - 1, timeline_y0 - 1),
            (timeline_x0 + timeline_width, timeline_y0 + timeline_height),
            border_color,
            1,
        )

        self.timeline_output_path.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(self.timeline_output_path), canvas):
            raise RuntimeError(f"failed to write timeline PNG to {self.timeline_output_path}")
        self.get_logger().info(f"saved frame-drop timeline PNG to {self.timeline_output_path}")

    @staticmethod
    def _build_timeline_summary(
        ordered_stats: list[DustFrameStat],
        drop_flags: list[bool],
    ) -> TimelineSummary:
        total_frames = len(ordered_stats)
        total_dropped_frames = int(sum(drop_flags))
        run_lengths: list[int] = []
        current_run = 0
        previous_frame_index: int | None = None

        for stat, is_dropped in zip(ordered_stats, drop_flags):
            contiguous = previous_frame_index is not None and stat.frame_index == previous_frame_index + 1
            if is_dropped:
                if current_run > 0 and not contiguous:
                    run_lengths.append(current_run)
                    current_run = 0
                current_run += 1
            elif current_run > 0:
                run_lengths.append(current_run)
                current_run = 0
            previous_frame_index = stat.frame_index

        if current_run > 0:
            run_lengths.append(current_run)

        longest_drop_interval = max(run_lengths) if run_lengths else 0
        average_drop_interval = float(sum(run_lengths) / len(run_lengths)) if run_lengths else 0.0
        return TimelineSummary(
            total_frames=total_frames,
            total_dropped_frames=total_dropped_frames,
            longest_drop_interval=longest_drop_interval,
            average_drop_interval=average_drop_interval,
            drop_run_count=len(run_lengths),
        )

    @staticmethod
    def _parse_float(value: str | None) -> float | None:
        if value in (None, ""):
            return None
        try:
            return float(value)
        except ValueError:
            return None

    @staticmethod
    def _parse_int(value: str | None, fallback: int | None = None) -> int | None:
        if value in (None, ""):
            return fallback
        try:
            return int(float(value))
        except ValueError:
            return fallback

    def compare_value(self, value: float, threshold: float) -> bool:
        return self.compare(value, threshold)

    def callback(self, msg: PointCloud2) -> None:
        incoming_frame_index = self.received_count
        lookup_frame_index = incoming_frame_index + self.args.frame_offset
        self.received_count += 1

        frame_stat = self.stats_by_frame.get(lookup_frame_index)
        if frame_stat is None:
            self.missing_stats_count += 1
            if self.args.missing_policy == "drop":
                self.dropped_count += 1
            else:
                self.publisher.publish(msg)
                self.forwarded_count += 1
            if self.missing_stats_count <= 5:
                self.get_logger().warning(
                    "No dust stats for frame, using missing policy: "
                    f"incoming_frame_index={incoming_frame_index}, "
                    f"lookup_frame_index={lookup_frame_index}, "
                    f"missing_policy={self.args.missing_policy}"
                )
            return

        if self.compare_value(frame_stat.metric_value, self.args.threshold):
            self.dropped_count += 1
            self.threshold_dropped_count += 1
            if self.threshold_dropped_count <= 5:
                self.get_logger().info(
                    "Dropping frame from dust stats: "
                    f"incoming_frame_index={incoming_frame_index}, "
                    f"csv_frame_index={frame_stat.frame_index}, "
                    f"frame_stem={frame_stat.frame_stem}, "
                    f"{frame_stat.metric_name}={frame_stat.metric_value:.6f}, "
                    f"threshold={self.args.threshold}"
                )
            return

        self.publisher.publish(msg)
        self.forwarded_count += 1

    def print_stats(self) -> None:
        self.get_logger().info(
            "Dust-aware LiDAR relay stats: "
            f"received={self.received_count}, "
            f"forwarded={self.forwarded_count}, "
            f"dropped={self.dropped_count}, "
            f"threshold_dropped={self.threshold_dropped_count}, "
            f"missing_stats={self.missing_stats_count}"
        )


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = DustAwareLidarDropRelay(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
