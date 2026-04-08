#!/usr/bin/env python3
"""
Camera Tape Coverage Detector (non-VLM)
======================================
Detects whether the lens is taped over by measuring how textureless / blurry
the central visible region is after cropping away the fisheye border.

Why this works:
- normal scene: many edges / high Laplacian variance
- tape on lens: very few edges / very low Laplacian variance

This version is intentionally simple and fast.
"""

import os
import re
import json
import time
import argparse
from datetime import datetime

import cv2
import numpy as np


# ─── Config ───────────────────────────────────────────────────────────────────

DEFAULT_CAM_DIR = "/Users/sagarcbellad/Downloads/BlockVisual_Folder/cam_0"
DEFAULT_SAMPLE_EVERY = 1
DEFAULT_FPS = 10
LOG_FILE = "/Users/sagarcbellad/Downloads/BlockVisual_Folder/cam_0_coverage_log.json"

# Crop based on the sample fisheye frame you shared (640x480 reference)
REF_W = 640
REF_H = 480
REF_CROP_LEFT = 100
REF_CROP_TOP = 20
REF_CROP_RIGHT = 540
REF_CROP_BOTTOM = 460

# Thresholds tuned from your two reference images
# uncovered crop: lap_var ~ 1012, edge_density ~ 0.088, grad_p95 ~ 229
# covered crop:   lap_var ~ 5.6,  edge_density ~ 0.000, grad_p95 ~ 13.4
DEFAULT_LAP_THRESH = 80.0
DEFAULT_EDGE_THRESH = 0.010
DEFAULT_GRAD_P95_THRESH = 35.0

RED = (0, 0, 255)
GREEN = (0, 200, 0)
YELLOW = (0, 215, 255)
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
CYAN = (255, 255, 0)


# ─── Crop Logic ───────────────────────────────────────────────────────────────

def get_scaled_crop_box(frame_w, frame_h):
    sx = frame_w / REF_W
    sy = frame_h / REF_H

    left = int(round(REF_CROP_LEFT * sx))
    top = int(round(REF_CROP_TOP * sy))
    right = int(round(REF_CROP_RIGHT * sx))
    bottom = int(round(REF_CROP_BOTTOM * sy))

    left = max(0, min(left, frame_w - 2))
    top = max(0, min(top, frame_h - 2))
    right = max(left + 1, min(right, frame_w))
    bottom = max(top + 1, min(bottom, frame_h))

    return left, top, right, bottom


def crop_frame_for_detection(bgr):
    h, w = bgr.shape[:2]
    left, top, right, bottom = get_scaled_crop_box(w, h)
    crop = bgr[top:bottom, left:right]
    return crop, (left, top, right, bottom)


# ─── Metrics ──────────────────────────────────────────────────────────────────

def compute_metrics(crop_bgr):
    gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)

    # Small blur to reduce sensor noise before metrics
    gray_blur = cv2.GaussianBlur(gray, (5, 5), 0)

    lap_var = float(cv2.Laplacian(gray_blur, cv2.CV_64F).var())

    edges = cv2.Canny(gray_blur, 80, 160)
    edge_density = float(np.count_nonzero(edges) / edges.size)

    gx = cv2.Sobel(gray_blur, cv2.CV_64F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray_blur, cv2.CV_64F, 0, 1, ksize=3)
    grad_mag = np.sqrt(gx * gx + gy * gy)
    grad_p95 = float(np.percentile(grad_mag, 95))

    return {
        "lap_var": lap_var,
        "edge_density": edge_density,
        "grad_p95": grad_p95,
    }


def classify_bgr_frame(bgr, lap_thresh, edge_thresh, grad_thresh):
    crop, crop_box = crop_frame_for_detection(bgr)
    m = compute_metrics(crop)

    # Taped-over frames are extremely low-texture in the center.
    is_covered = (
        m["lap_var"] < lap_thresh and
        m["edge_density"] < edge_thresh and
        m["grad_p95"] < grad_thresh
    )

    reason = (
        f"lap={m['lap_var']:.1f} "
        f"edge={m['edge_density']:.4f} "
        f"grad95={m['grad_p95']:.1f}"
    )
    source_label = "COVERED" if is_covered else "NOT_COVERED"
    return is_covered, source_label, reason, crop_box, m


# ─── Frame Utilities ──────────────────────────────────────────────────────────

def get_sorted_frames(cam_dir):
    pattern = re.compile(r'^(\d+)\.png$')
    frames = []

    for f in os.listdir(cam_dir):
        m = pattern.match(f)
        if m:
            frames.append((int(m.group(1)), os.path.join(cam_dir, f)))

    frames.sort(key=lambda x: x[0])
    return frames


def draw_overlay(frame_bgr, frame_num, is_covered, source_label="", reason="", crop_box=None):
    img = frame_bgr.copy()
    h, w = img.shape[:2]

    if is_covered:
        label = "⚠ CAMERA COVERED (TAPE)"
        color = RED
    else:
        label = "✓ CAMERA NOT COVERED"
        color = GREEN

    overlay = img.copy()
    cv2.rectangle(overlay, (0, 0), (w, 95), BLACK, -1)
    cv2.addWeighted(overlay, 0.55, img, 0.45, 0, img)

    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, label, (15, 34), font, 0.92, color, 2, cv2.LINE_AA)
    cv2.putText(img, f"Frame: {frame_num:05d}  [{source_label}]", (w - 360, 34), font, 0.58, WHITE, 1, cv2.LINE_AA)

    if reason:
        cv2.putText(img, reason[:110], (15, 68), font, 0.48, WHITE, 1, cv2.LINE_AA)

    if crop_box is not None:
        left, top, right, bottom = crop_box
        cv2.rectangle(img, (left, top), (right - 1, bottom - 1), CYAN, 2)
        cv2.putText(img, "analysis crop", (left + 6, max(18, top - 8)), font, 0.5, CYAN, 1, cv2.LINE_AA)

    if is_covered:
        cv2.rectangle(img, (0, 0), (w - 1, h - 1), RED, 6)

    return img


# ─── Logger ───────────────────────────────────────────────────────────────────

class CoverageLogger:
    def __init__(self, log_path):
        self.log_path = log_path
        self.events = []
        self._in_coverage = False
        self._start_frame = None

    def update(self, frame_num, is_covered):
        if is_covered and not self._in_coverage:
            self._in_coverage = True
            self._start_frame = frame_num
        elif not is_covered and self._in_coverage:
            self._in_coverage = False
            self.events.append({
                "start_frame": self._start_frame,
                "end_frame": frame_num - 1,
                "duration_frames": frame_num - self._start_frame,
                "timestamp": datetime.now().isoformat(),
            })

    def finalize(self, last_frame):
        if self._in_coverage:
            self.events.append({
                "start_frame": self._start_frame,
                "end_frame": last_frame,
                "duration_frames": last_frame - self._start_frame + 1,
                "timestamp": datetime.now().isoformat(),
            })
        self.save()

    def save(self):
        with open(self.log_path, "w") as f:
            json.dump({
                "total_coverage_events": len(self.events),
                "events": self.events,
                "generated_at": datetime.now().isoformat(),
            }, f, indent=2)

        print(f"\n[LOG] Coverage log saved to: {self.log_path}")
        print(f"[LOG] Total coverage events: {len(self.events)}")
        for e in self.events:
            print(f"      Frames {e['start_frame']} → {e['end_frame']}  ({e['duration_frames']} frames)")


# ─── Main Pipeline ────────────────────────────────────────────────────────────

def run(cam_dir, sample_every, fps, lap_thresh, edge_thresh, grad_thresh):
    frames = get_sorted_frames(cam_dir)
    if not frames:
        print(f"[ERROR] No PNG frames found in {cam_dir}")
        return

    print(f"[INFO] Found {len(frames)} frames in {cam_dir}")
    print(f"[INFO] sample_every={sample_every}")
    print(f"[INFO] Playback FPS: {fps}")
    print(f"[INFO] thresholds: lap<{lap_thresh}, edge<{edge_thresh}, grad95<{grad_thresh}")
    print("[INFO] Press 'q' to quit early, SPACE to pause/unpause.")

    logger = CoverageLogger(LOG_FILE)
    delay_ms = int(1000 / fps)

    paused = False
    window_name = "Camera Tape Coverage Detector"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, 960, 600)

    last_result = (False, "NOT_COVERED", "", None)

    for idx, (fn, fpath) in enumerate(frames):
        if not cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE):
            break

        bgr = cv2.imread(fpath)
        if bgr is None:
            continue

        if idx % sample_every == 0:
            last_result = classify_bgr_frame(bgr, lap_thresh, edge_thresh, grad_thresh)

        is_covered, source_label, reason, crop_box, _ = last_result
        if idx % sample_every != 0:
            source_label = f"HOLD/{source_label}"

        logger.update(fn, is_covered)

        display = draw_overlay(bgr, fn, is_covered, source_label, reason, crop_box)
        cv2.imshow(window_name, display)

        while True:
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                logger.finalize(fn)
                cv2.destroyAllWindows()
                return
            elif key == ord(' '):
                paused = not paused

            if not paused:
                break

            time.sleep(0.05)

        time.sleep(max(0, (delay_ms - 1) / 1000.0))

    cv2.destroyAllWindows()
    logger.finalize(frames[-1][0])
    print("[INFO] Playback complete.")


# ─── Entry Point ──────────────────────────────────────────────────────────────

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Camera tape coverage detector without VLM")
    parser.add_argument("--cam-dir", default=DEFAULT_CAM_DIR, help="Path to camera frame directory")
    parser.add_argument("--sample-every", type=int, default=DEFAULT_SAMPLE_EVERY, help="Classify every N frames")
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS, help="Playback FPS")
    parser.add_argument("--lap-thresh", type=float, default=DEFAULT_LAP_THRESH, help="Covered if Laplacian variance is below this")
    parser.add_argument("--edge-thresh", type=float, default=DEFAULT_EDGE_THRESH, help="Covered if edge density is below this")
    parser.add_argument("--grad-thresh", type=float, default=DEFAULT_GRAD_P95_THRESH, help="Covered if gradient 95th percentile is below this")
    args = parser.parse_args()

    run(
        args.cam_dir,
        args.sample_every,
        args.fps,
        args.lap_thresh,
        args.edge_thresh,
        args.grad_thresh,
    )
