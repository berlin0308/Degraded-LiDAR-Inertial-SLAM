"""Optional PyTorch Dataset wrapper."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from lidardustx.index import FrameRef, iter_dataset_root
from lidardustx.io import assert_label_matches_points, load_bin, load_boxes_txt, load_label


class LiDARDustXFrameDataset:
    """
    Random-access dataset over a list of FrameRef.

    Requires: numpy. For torch.Tensor outputs, install torch and pass return_torch=True.
    """

    def __init__(
        self,
        frames: list[FrameRef],
        *,
        check_labels: bool = True,
        return_torch: bool = False,
    ) -> None:
        self.frames = frames
        self.check_labels = check_labels
        self.return_torch = return_torch

    @classmethod
    def from_root(cls, root: str | Path, **kwargs: Any) -> LiDARDustXFrameDataset:
        return cls(iter_dataset_root(Path(root)), **kwargs)

    def __len__(self) -> int:
        return len(self.frames)

    def __getitem__(self, index: int) -> dict[str, Any]:
        fr = self.frames[index]
        if self.check_labels:
            assert_label_matches_points(fr.bin_path, fr.label_path)
        points = load_bin(fr.bin_path)
        labels = load_label(fr.label_path).reshape(-1)
        boxes = load_boxes_txt(fr.txt_path)
        meta = {"sensor": fr.sensor, "stem": fr.stem, "sequence_dir": str(fr.sequence_dir)}
        if self.return_torch:
            import torch

            return {
                "points": torch.from_numpy(points.astype(np.float32)),
                "labels": torch.from_numpy(labels.astype(np.int64)),
                "boxes": boxes,
                "meta": meta,
            }
        return {
            "points": points.astype(np.float32),
            "labels": labels.astype(np.int64),
            "boxes": boxes,
            "meta": meta,
        }
