from typing_extensions import override

import os
import sys
import urllib.parse

import numpy as np
import rerun as rr
import torch

from base import SemanticRgbdVis
import utils


def _image_to_hwc_numpy(rgb_img: torch.Tensor | np.ndarray) -> np.ndarray:
  """Convert torch / numpy image to HWC uint8 for rr.Image (row-major RGB)."""
  if isinstance(rgb_img, torch.Tensor):
    x = rgb_img.detach()
    if x.dim() == 3:
      d0, d1, d2 = x.shape[0], x.shape[1], x.shape[2]
      # CHW (e.g. 3xHxW from ROS): first dim is channel count, spatial axes larger.
      if d0 in (1, 3, 4) and d1 >= 8 and d2 >= 8:
        x = x.permute(1, 2, 0)
    if x.dtype in (torch.float16, torch.float32, torch.float64):
      if float(x.max()) <= 1.0 + 1e-3:
        x = (x * 255.0).clamp(0, 255).to(torch.uint8)
      else:
        x = x.clamp(0, 255).to(torch.uint8)
    else:
      x = x.to(torch.uint8)
    return x.contiguous().cpu().numpy()
  arr = np.asarray(rgb_img)
  if arr.ndim == 3 and arr.shape[0] in (1, 3, 4) and arr.shape[1] >= 8 and arr.shape[2] >= 8:
    arr = np.transpose(arr, (1, 2, 0))
  if arr.dtype in (np.float32, np.float64):
    if float(arr.max()) <= 1.0 + 1e-3:
      arr = (np.clip(arr, 0.0, 1.0) * 255.0).astype(np.uint8)
    else:
      arr = np.clip(arr, 0, 255).astype(np.uint8)
  return np.ascontiguousarray(arr.astype(np.uint8, copy=False))


def _env_truthy(name: str) -> bool:
  v = os.environ.get(name, "")
  return v.lower() in ("1", "true", "yes", "on")


def _init_rerun_output() -> None:
  """Output modes (first match wins):

  - RERUN_SAVE_RRD=/path/to/file.rrd — headless; stream to an .rrd file (open later in Rerun viewer).
  - RERUN_WEB_VIEWER=1 — gRPC + HTTP web viewer (see run_rerun_web_viewer.sh).
  - else — desktop viewer (spawn=True).
  """
  app_id = "semantic_mapping_vis"
  rrd_path = os.environ.get("RERUN_SAVE_RRD", "").strip()
  if rrd_path:
    rr.init(app_id, spawn=False)
    rr.save(rrd_path)
    print(f"[Rerun] Headless recording -> {rrd_path}", flush=True)
    return

  if not _env_truthy("RERUN_WEB_VIEWER"):
    rr.init(app_id, spawn=True)
    return

  if not hasattr(rr, "serve_grpc") or not hasattr(rr, "serve_web_viewer"):
    raise RuntimeError(
      "RERUN_WEB_VIEWER=1 requires rerun-sdk with rr.serve_grpc / rr.serve_web_viewer. "
      "Upgrade: pip install -U 'rerun-sdk>=0.15'"
    )

  grpc_port = int(os.environ.get("RERUN_GRPC_PORT", "9876"))
  web_port = int(os.environ.get("RERUN_WEB_PORT", "9090"))
  open_browser = _env_truthy("RERUN_OPEN_BROWSER")

  rr.init(app_id, spawn=False)
  server_uri = rr.serve_grpc(grpc_port=grpc_port)
  rr.serve_web_viewer(
    connect_to=server_uri,
    web_port=web_port,
    open_browser=open_browser,
  )
  # With open_browser=False, opening http://host:port/ alone shows the generic welcome UI with no
  # recording; the viewer needs the gRPC URL in the query string (+ must be encoded as %2B).
  viewer_base = os.environ.get("RERUN_WEB_VIEWER_URL", "http://127.0.0.1").rstrip("/")
  viewer_open_url = (
    f"{viewer_base}:{web_port}/?url={urllib.parse.quote(server_uri, safe='')}"
  )
  print(
    f"[Rerun] Web viewer: gRPC {server_uri} | HTTP {web_port} (open_browser={open_browser}).",
    file=sys.stderr,
    flush=True,
  )
  print(
    f"[Rerun] Open this URL in your browser (required when open_browser=0): {viewer_open_url}",
    file=sys.stderr,
    flush=True,
  )
  # Single-line stdout for scripts / logs (easy to grep).
  print(f"RERUN_OPEN_URL={viewer_open_url}", flush=True)
  url_file = os.environ.get("RERUN_OPEN_URL_FILE", "").strip()
  if url_file:
    try:
      with open(url_file, "w", encoding="utf-8") as fh:
        fh.write(viewer_open_url + "\n")
      print(f"[Rerun] Wrote open URL to {url_file}", file=sys.stderr, flush=True)
    except OSError as exc:
      print(f"[Rerun] WARN: could not write {url_file}: {exc}", file=sys.stderr, flush=True)
  print(
    f"[Rerun] Remote SSH (both ports required — omitting {grpc_port} causes "
    f"\"Failed to fetch\" / gRPC proxy errors in the browser):",
    file=sys.stderr,
    flush=True,
  )
  print(
    f"[Rerun]   ssh -L {web_port}:127.0.0.1:{web_port} -L {grpc_port}:127.0.0.1:{grpc_port} user@server",
    file=sys.stderr,
    flush=True,
  )
  print(
    f"[Rerun] VS Code / Cursor: forward local ports {web_port} and {grpc_port} to the same on the remote.",
    file=sys.stderr,
    flush=True,
  )


class RerunVis(SemanticRgbdVis):
  """Semantic RGBD visualizer using ReRun.io"""
  def __init__(self, intrinsics_3x3: torch.FloatTensor, img_size = None,
               base_point_size = None,
               global_heat_scale = False,
               pose_period = 1, img_period = 1, pc_period = 1,
               feat_proj_basis_path = None, split_label_vis = False):
    super().__init__(intrinsics_3x3, img_size, base_point_size,
                     global_heat_scale, pose_period, img_period, pc_period,
                     feat_proj_basis_path)

    _init_rerun_output()
    # ROS bridge uses only "ros_time" (see rerun_visualizer callbacks); avoid mixing
    # stable_time so Spatial2DView and 3D data share one timeline.
    self.base_name = "map"

    rr.log(self.base_name, rr.ViewCoordinates.FLU, static=True)

    rr.log(self.base_name,
      rr.Arrows3D(
        vectors=[[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        colors=[[255, 0, 0], [0, 255, 0], [0, 0, 255]],
      ))
    # Default resolution for rr.Pinhole when no RGB/depth was logged yet (LiDAR-only).
    # Must match intrinsics cx/cy scale (rerun_visualizer.py uses 640x480 K).
    self.height = 480
    self.width = 640
    self.prev_pose_4x4 = None
    self.split_label_vis = split_label_vis

  @override
  def _log_rgb_image(self, rgb_img, layer = "rgb"):
    super()._log_rgb_image(rgb_img, layer)
    hwc = _image_to_hwc_numpy(rgb_img)
    self.height, self.width = int(hwc.shape[0]), int(hwc.shape[1])
    rr.log(f"{self.base_name}/pinhole/{layer}", rr.Image(hwc))

  @override
  def _log_depth_image(self, depth_img, layer = "depth"):
    self.height, self.width = depth_img.shape
    self.img_updated = True
    rr.log(f"{self.base_name}/pinhole/{layer}", rr.DepthImage(depth_img))

  @override
  def _log_pose(self, pose_4x4, layer = "pose"):
    super()._log_pose(pose_4x4, layer)
    h = int(self.height) if self.height is not None else 480
    w = int(self.width) if self.width is not None else 640
    if h < 1 or w < 1:
      h, w = 480, 640
    # Pinhole must live on the same entity as Spatial2DView origin (/map/pinhole/camera),
    # not under /map/tf, or the 2D view shows "Entity not found" / timeline warnings.
    cam_path = f"{self.base_name}/pinhole/camera"
    rr.log(
        cam_path,
        rr.Pinhole(
            image_from_camera=self.intrinsics_3x3,
            height=h,
            width=w,
            camera_xyz=rr.ViewCoordinates.RDF,
        ),
    )
    rr_transform = rr.Transform3D(translation=pose_4x4[:3, 3],
                                  mat3x3=pose_4x4[:3, :3], from_parent=False)
    rr.log(f"{self.base_name}/tf", rr_transform)
    self.prev_pose_4x4 = pose_4x4

  @override
  def _log_pc(self, pc_xyz, pc_rgb = None, pc_radii = None, layer = "rgb"):
    super()._log_pc(pc_xyz, pc_rgb, layer)
    radii = self.base_point_size if pc_radii is None else pc_radii
    rr.log(f"{self.base_name}/{layer}",
           rr.Points3D(positions=pc_xyz, colors=pc_rgb, radii=radii))

  @override
  def _log_arrows(self, origins, dirs, rgb = None, layer="arrows"):
    super()._log_arrows(origins, dirs, rgb, layer)
    rr.log(f"{self.base_name}/{layer}_arr",
           rr.Arrows3D(vectors=dirs*self.base_point_size*5, origins=origins,
                       colors=rgb, radii=self.base_point_size/3))

  @override
  def _log_label_pc(self, pc_xyz, pc_labels = None, layer = "label"):
    super()._log_label_pc(pc_xyz, pc_labels, layer)
    if self.split_label_vis and len(pc_labels.shape)==1 and pc_labels.shape[0] > 0:
      unique = torch.unique(pc_labels)
      pc_labels_onehot = torch.nn.functional.one_hot(pc_labels)
      for i in unique:
        rr.log(f"{self.base_name}/{layer}_pc/{i}", 
               rr.Points3D(positions=pc_xyz[pc_labels_onehot[..., i]==1], class_ids=i,
               radii=self.base_point_size))
    else:
      rr.log(f"{self.base_name}/{layer}_pc",
            rr.Points3D(positions=pc_xyz, class_ids=pc_labels,
                        radii=self.base_point_size))

  @override
  def _log_label_arrows(self, origins, dirs, labels, layer="arrow_labels"):
    super()._log_label_arrows(origins, dirs, labels, layer)
    if self.split_label_vis and len(labels.shape)==1 and labels.shape[0] > 0:
      unique = torch.unique(labels)
      labels_onehot = torch.nn.functional.one_hot(labels)
      for i in unique:
        m = labels_onehot[..., i]==1
        rr.log(f"{self.base_name}/{layer}_arr/{i}",
              rr.Arrows3D(vectors=(dirs*self.base_point_size*5)[m], origins=origins[m],
                          class_ids=i, radii=self.base_point_size/3))
    else:
      rr.log(f"{self.base_name}/{layer}_arr",
            rr.Arrows3D(vectors=dirs*self.base_point_size*5, origins=origins,
                        class_ids=labels, radii=self.base_point_size/3))

  def _log_box(self, box_mins, box_maxs, layer = ""):
    box_centers = (box_maxs + box_mins) / 2
    box_half_sizes = (box_maxs - box_mins) / 2
    rr.log(f"{self.base_name}/{layer}_boxes",
           rr.Boxes3D(centers=box_centers, half_sizes=box_half_sizes))


  def _log_axes(self, pose_4x4, layer="axes"):
    for i in range(pose_4x4.shape[0]):
      rr_transform = rr.Transform3D(
        translation=pose_4x4[i, :3, 3], mat3x3=pose_4x4[i, :3, :3],
        from_parent=False, axis_length=1.0,
        scale=2)
      rr.log(f"{self.base_name}/{layer}/{i}", rr_transform)

  @override
  def next_frame(self, timestamp = None):
    super().next_frame(timestamp)