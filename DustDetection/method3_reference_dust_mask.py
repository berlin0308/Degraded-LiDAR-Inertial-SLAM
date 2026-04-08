#!/usr/bin/env python3
"""
Reference-frame dust masking for static-camera sequences.

Why this exists:
- Dust / smoke plumes are amorphous and semi-transparent.
- Open-vocabulary detectors (GroundingDINO / YOLO-World) usually fail because
  they are built for objects with stable shape semantics, not transient veils.
- If the camera is static or nearly static, a much better strategy is to compare
  each frame to a clean reference frame and estimate how much veiling dust has
  been added.

Method:
1) Choose a clean reference image (manually recommended).
2) Estimate an atmospheric light / dust color A from bright, low-saturation,
   changed pixels in the current frame.
3) Estimate a per-pixel dust alpha using a simple scattering model:
      I = (1 - alpha) * J + alpha * A
   where J is the reference frame and I is the current frame.
4) Combine alpha with texture loss and desaturation cues.
5) Threshold, clean up with morphology, and save score / mask / overlay.

This works best when:
- the camera is static,
- the scene has at least one relatively clean reference frame,
- the dust visibly veils scene texture.

It is NOT a general-purpose detector for arbitrary internet images.

Run this
python method3_reference_dust_mask.py \
  --data-dir Data \
  --pattern "*.jpg" \
  --background Data/frame_64.jpg \
  --output-dir Results_ReferenceDust \
  --threshold 0.50 \
  --save-score
"""

from __future__ import annotations

import argparse
import glob
import os
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

import cv2
import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Dust masking with a clean reference frame")
    parser.add_argument("--data-dir", default="Data", help="Folder containing input images")
    parser.add_argument("--pattern", default="*.jpg", help="Glob pattern inside data-dir")
    parser.add_argument(
        "--background",
        default=None,
        help="Path to a clean reference frame. Strongly recommended. If omitted, one is auto-selected.",
    )
    parser.add_argument("--output-dir", default="Results_ReferenceDust", help="Output folder")
    parser.add_argument(
        "--threshold",
        type=float,
        default=0.50,
        help="Threshold on the combined dust score (0..1). Lower = more aggressive.",
    )
    parser.add_argument(
        "--top-ignore-frac",
        type=float,
        default=0.18,
        help="Ignore this top fraction of the frame to avoid masking sky.",
    )
    parser.add_argument(
        "--min-area",
        type=int,
        default=300,
        help="Remove connected components smaller than this many pixels.",
    )
    parser.add_argument(
        "--save-score",
        action="store_true",
        help="Also save a grayscale score map for tuning.",
    )
    parser.add_argument(
        "--roi-mask",
        default=None,
        help="Optional binary ROI mask image (white=allowed, black=ignored). Useful to restrict to roadway/perception region.",
    )
    parser.add_argument(
        "--strip-green-annotations",
        action="store_true",
        help="Inpaint bright green annotation boxes/lines before processing. Useful only for the archived outputs you uploaded.",
    )
    return parser.parse_args()


def find_images(data_dir: str, pattern: str) -> List[str]:
    paths = sorted(glob.glob(os.path.join(data_dir, pattern)))
    return [p for p in paths if os.path.isfile(p)]


def load_bgr(path: str) -> np.ndarray:
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError(f"Could not read image: {path}")
    return img


def strip_green_annotations(img: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    green = (
        (hsv[:, :, 0] > 45)
        & (hsv[:, :, 0] < 85)
        & (hsv[:, :, 1] > 120)
        & (hsv[:, :, 2] > 120)
    ).astype(np.uint8) * 255
    green = cv2.dilate(green, np.ones((3, 3), np.uint8), iterations=1)
    return cv2.inpaint(img, green, 3, cv2.INPAINT_TELEA)


def auto_select_background(paths: Iterable[str], strip_green: bool = False) -> str:
    """
    Heuristic: pick the frame with the highest mean Laplacian magnitude in the
    mid/upper roadway region. Dust usually lowers local contrast.
    Manual selection is still preferred.
    """
    best_score = -1.0
    best_path = None
    for p in paths:
        img = load_bgr(p)
        if strip_green:
            img = strip_green_annotations(img)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
        lap = np.abs(cv2.Laplacian(gray, cv2.CV_32F, ksize=3))
        h, w = gray.shape
        roi = lap[int(0.18 * h) : int(0.76 * h), int(0.28 * w) : int(0.92 * w)]
        score = float(roi.mean())
        if score > best_score:
            best_score = score
            best_path = p
    if best_path is None:
        raise RuntimeError("Could not auto-select a background frame")
    return best_path


def estimate_airlight(curr_bgr: np.ndarray, ref_bgr: np.ndarray) -> np.ndarray:
    """
    Estimate a dust/airlight color from bright, low-saturation pixels that differ
    from the reference.
    """
    curr_hsv = cv2.cvtColor(curr_bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    diff = np.mean(np.abs(curr_bgr.astype(np.float32) - ref_bgr.astype(np.float32)), axis=2)
    candidate = (curr_hsv[:, :, 2] > 160) & (curr_hsv[:, :, 1] < 90) & (diff > 15)
    if int(candidate.sum()) < 50:
        return np.array([220.0, 220.0, 220.0], dtype=np.float32)
    return np.percentile(curr_bgr[candidate].astype(np.float32), 95, axis=0)


def compute_score(curr_bgr: np.ndarray, ref_bgr: np.ndarray) -> np.ndarray:
    curr = curr_bgr.astype(np.float32)
    ref = ref_bgr.astype(np.float32)

    airlight = estimate_airlight(curr_bgr, ref_bgr)

    # Scattering-model alpha estimate.
    denom = np.maximum(airlight[None, None, :] - ref, 25.0)
    alpha = np.clip((curr - ref) / denom, 0.0, 1.0)
    alpha = np.median(alpha, axis=2)

    curr_hsv = cv2.cvtColor(curr_bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    ref_hsv = cv2.cvtColor(ref_bgr, cv2.COLOR_BGR2HSV).astype(np.float32)

    curr_gray = cv2.cvtColor(curr_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    ref_gray = cv2.cvtColor(ref_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)

    curr_grad = np.abs(cv2.Laplacian(curr_gray, cv2.CV_32F, ksize=3))
    curr_grad = cv2.GaussianBlur(curr_grad, (0, 0), 1.0)
    ref_grad = np.abs(cv2.Laplacian(ref_gray, cv2.CV_32F, ksize=3))
    ref_grad = cv2.GaussianBlur(ref_grad, (0, 0), 1.0)

    texture_drop = np.clip((ref_grad - curr_grad) / 40.0, 0.0, 1.0)
    saturation_drop = np.clip((ref_hsv[:, :, 1] - curr_hsv[:, :, 1]) / 80.0, 0.0, 1.0)
    brightness_gain = np.clip((curr_hsv[:, :, 2] - ref_hsv[:, :, 2]) / 70.0, 0.0, 1.0)

    # Weighted score. Alpha does most of the work; texture/saturation/brightness help reject false positives.
    score = 0.58 * alpha + 0.22 * texture_drop + 0.12 * saturation_drop + 0.08 * brightness_gain

    # Gate out weak unsupported responses.
    gate = (
        (alpha > 0.40)
        | ((texture_drop > 0.12) & (brightness_gain > 0.08))
        | ((saturation_drop > 0.18) & (brightness_gain > 0.08))
    )
    score *= gate.astype(np.float32)

    return np.clip(score, 0.0, 1.0)


def binarize_score(
    score: np.ndarray,
    threshold: float,
    top_ignore_frac: float,
    min_area: int,
    roi_mask: Optional[np.ndarray] = None,
) -> np.ndarray:
    mask = (score > threshold).astype(np.uint8) * 255
    h, w = mask.shape
    top_ignore = int(top_ignore_frac * h)
    if top_ignore > 0:
        mask[:top_ignore, :] = 0

    if roi_mask is not None:
        if roi_mask.shape != mask.shape:
            roi_mask = cv2.resize(roi_mask, (w, h), interpolation=cv2.INTER_NEAREST)
        mask[roi_mask == 0] = 0

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8), iterations=1)

    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    clean = np.zeros_like(mask)
    for lab in range(1, n):
        area = int(stats[lab, cv2.CC_STAT_AREA])
        if area >= min_area:
            clean[labels == lab] = 255
    return clean


def overlay_mask(img: np.ndarray, mask: np.ndarray) -> np.ndarray:
    out = img.copy()
    sel = mask > 0
    out[sel] = (0.58 * out[sel] + 0.42 * np.array([0, 0, 255])).astype(np.uint8)
    return out


def main() -> None:
    args = parse_args()

    image_paths = find_images(args.data_dir, args.pattern)
    if not image_paths:
        raise SystemExit(f"No images found in {args.data_dir!r} with pattern {args.pattern!r}")

    output_dir = Path(args.output_dir)
    masks_dir = output_dir / "Masks"
    overlays_dir = output_dir / "Overlays"
    scores_dir = output_dir / "Scores"
    masks_dir.mkdir(parents=True, exist_ok=True)
    overlays_dir.mkdir(parents=True, exist_ok=True)
    if args.save_score:
        scores_dir.mkdir(parents=True, exist_ok=True)

    if args.background is None:
        background_path = auto_select_background(image_paths, strip_green=args.strip_green_annotations)
        print(f"[info] Auto-selected background frame: {background_path}")
        print("[info] For best results, pass --background with a known clean frame.")
    else:
        background_path = args.background
        print(f"[info] Using background frame: {background_path}")

    ref_bgr = load_bgr(background_path)
    if args.strip_green_annotations:
        ref_bgr = strip_green_annotations(ref_bgr)

    roi_mask = None
    if args.roi_mask:
        roi_mask = cv2.imread(args.roi_mask, cv2.IMREAD_GRAYSCALE)
        if roi_mask is None:
            raise SystemExit(f"Could not read ROI mask: {args.roi_mask}")

    for path in image_paths:
        name = Path(path).name
        print(f"[info] Processing {name}")
        curr_bgr = load_bgr(path)
        if args.strip_green_annotations:
            curr_bgr = strip_green_annotations(curr_bgr)

        score = compute_score(curr_bgr, ref_bgr)
        mask = binarize_score(
            score,
            threshold=args.threshold,
            top_ignore_frac=args.top_ignore_frac,
            min_area=args.min_area,
            roi_mask=roi_mask,
        )
        overlay = overlay_mask(curr_bgr, mask)

        cv2.imwrite(str(masks_dir / f"mask_{name}"), mask)
        cv2.imwrite(str(overlays_dir / f"overlay_{name}"), overlay)
        if args.save_score:
            cv2.imwrite(str(scores_dir / f"score_{name}"), (255.0 * score).astype(np.uint8))

    print(f"[done] Results written to {output_dir}")


if __name__ == "__main__":
    main()
