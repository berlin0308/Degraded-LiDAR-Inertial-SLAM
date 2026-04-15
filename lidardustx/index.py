"""Enumerate LiDARDustX frames under a dataset root."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from lidardustx.constants import SENSOR_SUBDIRS


@dataclass(frozen=True)
class FrameRef:
    sensor: str
    stem: str
    bin_path: Path
    label_path: Path
    txt_path: Path

    @property
    def sequence_dir(self) -> Path:
        return self.bin_path.parent


def _is_frame_triplet(stem: str, directory: Path) -> bool:
    b = directory / f"{stem}.bin"
    l = directory / f"{stem}.label"
    t = directory / f"{stem}.txt"
    return b.is_file() and l.is_file() and t.is_file()


def list_frames_in_sequence(seq_dir: Path) -> list[FrameRef]:
    """All frames in one sequence folder (directory containing .bin/.label/.txt triplets)."""
    stems: set[str] = set()
    for p in seq_dir.glob("*.bin"):
        stems.add(p.stem)
    out: list[FrameRef] = []
    for stem in sorted(stems):
        if not _is_frame_triplet(stem, seq_dir):
            continue
        sensor = seq_dir.parent.name if seq_dir.parent.name in SENSOR_SUBDIRS else seq_dir.name
        out.append(
            FrameRef(
                sensor=sensor,
                stem=stem,
                bin_path=seq_dir / f"{stem}.bin",
                label_path=seq_dir / f"{stem}.label",
                txt_path=seq_dir / f"{stem}.txt",
            )
        )
    return out


def iter_dataset_root(root: Path) -> list[FrameRef]:
    """
    Walk official layout: root/<sensor>/<sequence_dir>/frame_*.bin

    Also supports flat root/<sequence>/ if sensor is unknown.
    """
    root = Path(root)
    frames: list[FrameRef] = []
    if not root.is_dir():
        return frames

    for sensor_dir in sorted(root.iterdir()):
        if not sensor_dir.is_dir():
            continue
        if sensor_dir.name in SENSOR_SUBDIRS:
            # Official release can be either:
            # 1) root/<sensor>/<sequence_dir>/*.{bin,label,txt}
            # 2) root/<sensor>/sequence_*.{bin,label,txt} (flat under sensor dir)
            has_direct_bins = any(sensor_dir.glob("*.bin"))
            if has_direct_bins:
                frames.extend(list_frames_in_sequence(sensor_dir))
            for seq in sorted(sensor_dir.iterdir()):
                if seq.is_dir():
                    frames.extend(list_frames_in_sequence(seq))
        else:
            # treat as sequence folder directly under root
            frames.extend(list_frames_in_sequence(sensor_dir))
    return frames


def split_by_sequence(
    frames: list[FrameRef], val_fraction: float = 0.1, seed: int = 0
) -> tuple[list[FrameRef], list[FrameRef]]:
    """Deterministic split by sequence directory (no frame leakage)."""
    import hashlib

    seqs: dict[Path, list[FrameRef]] = {}
    for f in frames:
        seqs.setdefault(f.sequence_dir, []).append(f)
    seq_keys = sorted(seqs.keys(), key=lambda p: str(p))
    train: list[FrameRef] = []
    val: list[FrameRef] = []
    for seq in seq_keys:
        payload = f"{seed}:{seq}".encode()
        h = int(hashlib.md5(payload, usedforsecurity=False).hexdigest(), 16)
        if (h % 1000) / 1000.0 < val_fraction:
            val.extend(seqs[seq])
        else:
            train.extend(seqs[seq])
    return train, val
