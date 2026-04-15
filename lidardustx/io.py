"""Load LiDARDustX .bin / .label / .txt files."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import numpy as np


def load_bin(path: str | Path, *, point_dtype: np.dtype = np.float32, fields: int = 4) -> np.ndarray:
    """
    Load raw point cloud from .bin (default: 4 float32 per point: x, y, z, intensity).

    If file size is not divisible by fields * itemsize, raises ValueError.
    """
    path = Path(path)
    raw = np.fromfile(path, dtype=point_dtype)
    stride = fields * np.dtype(point_dtype).itemsize
    if raw.nbytes % stride != 0:
        raise ValueError(
            f"{path}: size {raw.nbytes} not divisible by point stride {stride} "
            f"(fields={fields}, dtype={point_dtype})"
        )
    n = raw.size // fields
    return raw.reshape(n, fields)


def load_label(path: str | Path) -> np.ndarray:
    """Load per-point uint8 labels (shape N or Nx1)."""
    path = Path(path)
    labels = np.fromfile(path, dtype=np.uint8)
    if labels.ndim == 1:
        return labels.reshape(-1, 1)
    return labels


@dataclass
class Box3D:
    """One row from .txt: class height width length x y z angle (README order)."""

    class_id: int
    height: float
    width: float
    length: float
    x: float
    y: float
    z: float
    yaw: float


def load_boxes_txt(path: str | Path) -> list[Box3D]:
    """
    Parse 3D box annotation file.
    Each line: class height width length x y z angle
    Empty lines and lines starting with # are skipped.
    """
    path = Path(path)
    boxes: list[Box3D] = []
    text = path.read_text(encoding="utf-8", errors="replace").strip()
    if not text:
        return boxes
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) < 8:
            continue
        vals = [float(parts[i]) for i in range(1, 8)]
        boxes.append(
            Box3D(
                class_id=int(float(parts[0])),
                height=vals[0],
                width=vals[1],
                length=vals[2],
                x=vals[3],
                y=vals[4],
                z=vals[5],
                yaw=vals[6],
            )
        )
    return boxes


def validate_frame(bin_path: str | Path, label_path: str | Path | None) -> tuple[int, int | None]:
    """
    Return (num_points, num_label_bytes or None).
    If label_path is None or missing, second value is None.
    """
    pts = load_bin(bin_path)
    n = pts.shape[0]
    if label_path is None:
        return n, None
    lp = Path(label_path)
    if not lp.is_file():
        return n, None
    lab = load_label(lp)
    return n, lab.size


def assert_label_matches_points(bin_path: str | Path, label_path: str | Path) -> None:
    n, m = validate_frame(bin_path, label_path)
    if m is None:
        raise FileNotFoundError(label_path)
    if m != n:
        raise ValueError(f"Label count {m} != point count {n} for {bin_path}")
