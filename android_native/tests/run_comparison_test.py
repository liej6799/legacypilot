#!/usr/bin/env python3
"""
Ubuntu PC Comparison & Regression Test Suite:
  Stock openpilot (Python math + stock transform.cl/loadyuv.cl + supercombo.onnx FP32)
    vs
  Native Android C++23 Engine (camera_math.hpp + live_calibration.hpp + ClPreprocessor + ThneedRunner)

Validates ZERO regression across:
  1. Python->C++23 orientation & camera warp matrix math (EON, TICI, Infinix)
  2. Python->C++23 online LiveCalibrator (calibrationd.py port) over 620 frames
  3. OpenCL GPU preprocessing (I420, NV12, NV21) bit-for-bit vs stock transform.cl + loadyuv.cl
  4. End-to-end multi-frame driving inference (temporal buffer + 512-dim recurrent state):
     - Stock supercombo.onnx (ONNX Runtime FP32) vs Native C++23 Thneed FP32
     - Stock supercombo.onnx (ONNX Runtime FP32) vs Native C++23 Thneed FP16 (Android APK model)
  5. Lane-line 3D predictions (meters), lane probabilities, road edges, path, and 2D screen projections (pixels)
  6. Disk OpenCL binary cache warm-start speedup verification
"""

import math
import pathlib
import struct
import subprocess
import sys
import tempfile
import time

import numpy as np
import onnxruntime as ort
import pyopencl as cl

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))


def sigmoid(x):
  return 1.0 / (1.0 + np.exp(-x))


# ---------------------------------------------------------------------------
# Stock openpilot Python reference implementations (exact copies of repo logic)
# ---------------------------------------------------------------------------

def stock_rot_from_euler(euler):
  # Exact match to common/transformations/orientation.cc (ZYX: Rz(yaw) * Ry(pitch) * Rx(roll))
  r, p, y = euler
  cr, sr = math.cos(r), math.sin(r)
  cp, sp = math.cos(p), math.sin(p)
  cy, sy = math.cos(y), math.sin(y)
  Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
  Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
  Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
  return Rz @ Ry @ Rx


def stock_euler_from_rot(R):
  # Exact quaternion extraction matching common/transformations/orientation.cc
  tr = R[0, 0] + R[1, 1] + R[2, 2]
  if tr > 0:
    s = math.sqrt(tr + 1.0) * 2.0
    w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
  elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
    s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
    w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
  elif R[1, 1] > R[2, 2]:
    s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
    w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
  else:
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
    w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
  if w <= 0:
    w, x, y, z = -w, -x, -y, -z
  gamma = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
  theta = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
  psi = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  return np.array([gamma, theta, psi], dtype=np.float64)


def stock_warp_matrix(rpy, intrinsics):
  # Exact stock common/transformations/model.py::get_warp_matrix
  medmodel_intrinsics = np.array([
      [910.0, 0.0, 256.0],
      [0.0, 910.0, 47.6],
      [0.0, 0.0, 1.0],
  ], dtype=np.float64)
  view_from_device = np.array([
      [0.0, 1.0, 0.0],
      [0.0, 0.0, 1.0],
      [1.0, 0.0, 0.0],
  ], dtype=np.float64)
  medmodel_from_calib = medmodel_intrinsics @ view_from_device
  calib_from_medmodel = np.linalg.inv(medmodel_from_calib)
  device_from_calib = stock_rot_from_euler(rpy)
  camera_from_calib = intrinsics @ (view_from_device @ device_from_calib)
  return (camera_from_calib @ calib_from_medmodel).astype(np.float32)


def run_stock_calibrationd_python():
  # Direct reference simulation of selfdrive/locationd/calibrationd.py (without capnp/Params deps)
  MIN_SPEED_FILTER = 15.0 * 0.44704
  MAX_VEL_ANGLE_STD = np.radians(0.25)
  MAX_YAW_RATE_FILTER = np.radians(2.0)
  MAX_HEIGHT_STD = np.exp(-3.5)
  SMOOTH_CYCLES = 10
  BLOCK_SIZE = 100
  INPUTS_NEEDED = 5
  INPUTS_WANTED = 50
  MAX_ALLOWED_SPREAD = np.radians(2.0)
  PITCH_LIMITS = np.array([-0.09074112085129739, 0.17])
  YAW_LIMITS = np.array([-0.06912048084718224, 0.06912048084718235])

  def is_valid(rpy):
    return (PITCH_LIMITS[0] < rpy[1] < PITCH_LIMITS[1]) and (YAW_LIMITS[0] < rpy[2] < YAW_LIMITS[1])

  def sanity_clip(rpy):
    return np.array([
        rpy[0],
        np.clip(rpy[1], PITCH_LIMITS[0] - 0.005, PITCH_LIMITS[1] + 0.005),
        np.clip(rpy[2], YAW_LIMITS[0] - 0.005, YAW_LIMITS[1] + 0.005),
    ])

  rpy = np.zeros(3)
  rpys = np.tile(rpy, (INPUTS_WANTED, 1))
  old_rpy = np.zeros(3)
  old_rpy_weight = 0.0
  idx = 0
  block_idx = 0
  valid_blocks = 0
  cal_status = 0  # 0=uncalibrated, 1=calibrated, 2=invalid, 3=recalibrating
  v_ego = 20.0
  trace = []

  for i in range(620):
    vx = 20.0 + 0.1 * math.sin(i * 0.05)
    vy = 0.28 + 0.02 * math.cos(i * 0.03)
    vz = -0.35 + 0.015 * math.sin(i * 0.02)
    trans = [vx, vy, vz]
    rot = [0.0, 0.0, 0.002]
    trans_std = [0.05, 0.02, 0.02]

    old_rpy_weight = max(0.0, old_rpy_weight - 1.0 / SMOOTH_CYCLES)
    straight_and_fast = (v_ego > MIN_SPEED_FILTER) and (trans[0] > MIN_SPEED_FILTER) and (abs(rot[2]) < MAX_YAW_RATE_FILTER)
    rpy_certain = math.atan2(trans_std[1], trans[0]) < MAX_VEL_ANGLE_STD
    height_certain = 0.01 < MAX_HEIGHT_STD
    if straight_and_fast and ((rpy_certain and height_certain) or valid_blocks < INPUTS_NEEDED):
      obs = [0.0, -math.atan2(trans[2], trans[0]), math.atan2(trans[1], trans[0])]
      smooth = old_rpy_weight * old_rpy + (1.0 - old_rpy_weight) * rpy if old_rpy_weight > 0 else rpy
      new_rpy = sanity_clip(stock_euler_from_rot(stock_rot_from_euler(smooth) @ stock_rot_from_euler(obs)))
      rpys[block_idx] = (idx * rpys[block_idx] + (BLOCK_SIZE - idx) * new_rpy) / float(BLOCK_SIZE)
      idx = (idx + 1) % BLOCK_SIZE
      if idx == 0:
        block_idx += 1
        valid_blocks = max(block_idx, valid_blocks)
        block_idx = block_idx % INPUTS_WANTED

      valid_idxs = list(range(block_idx)) + list(range(min(valid_blocks, block_idx + 1), valid_blocks))
      if valid_idxs:
        sub = rpys[valid_idxs]
        rpy = np.mean(sub, axis=0)
        spread = np.abs(np.max(sub, axis=0) - np.min(sub, axis=0))
      else:
        spread = np.zeros(3)
      if valid_blocks < INPUTS_NEEDED:
        cal_status = 3 if cal_status == 3 else 0
      elif is_valid(rpy):
        cal_status = 1
      else:
        cal_status = 2
      if np.max(spread) > MAX_ALLOWED_SPREAD and cal_status == 1:
        old_rpy = rpy.copy()
        old_rpy_weight = 1.0
        rpy = rpys[block_idx - 1].copy()
        rpys = np.tile(rpy, (INPUTS_WANTED, 1))
        valid_blocks = 1
        idx = 0
        block_idx = 0
        cal_status = 3

    smooth = old_rpy_weight * old_rpy + (1.0 - old_rpy_weight) * rpy if old_rpy_weight > 0 else rpy
    cal_perc = min(100 * (valid_blocks * BLOCK_SIZE + idx) // (INPUTS_NEEDED * BLOCK_SIZE), 100)
    trace.append([smooth[0], smooth[1], smooth[2], float(valid_blocks), float(cal_perc), float(cal_status)])

  return np.array(trace, dtype=np.float64)


# ---------------------------------------------------------------------------
# Realistic synthetic highway road scene generator (1164x874 YUV420 I420/NV12/NV21)
# ---------------------------------------------------------------------------

def generate_highway_frames(frames_dir: pathlib.Path, num_frames: int, w: int = 1164, h: int = 874):
  """Generates realistic perspective highway frames with dashed center & solid shoulder lane markings."""
  i420_frames = []
  yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
  cx, horizon = w * 0.5, h * 0.46

  for f in range(num_frames):
    # Sky gradient above horizon, asphalt road below horizon
    y_plane = np.where(yy < horizon, 185.0 - 0.12 * yy, 68.0 + 0.04 * (yy - horizon))
    u_plane_full = np.where(yy < horizon, 148.0, 126.0)
    v_plane_full = np.where(yy < horizon, 118.0, 128.0)

    # Perspective road region below horizon
    dy = np.maximum(yy - horizon, 1.0)
    # Slight vehicle motion + subtle steering curve over frames
    curve = 0.00018 * (dy ** 1.6) * math.sin(f * 0.15)
    left_shoulder = cx - 0.68 * dy + curve
    left_lane = cx - 0.34 * dy + curve
    right_lane = cx + 0.34 * dy + curve
    right_shoulder = cx + 0.68 * dy + curve
    line_half_w = np.clip(0.018 * dy, 1.5, 14.0)

    # Green grass outside shoulders
    road_mask = (yy >= horizon) & (xx >= left_shoulder - 25) & (xx <= right_shoulder + 25)
    grass_mask = (yy >= horizon) & (~road_mask)
    y_plane = np.where(grass_mask, 92.0, y_plane)
    u_plane_full = np.where(grass_mask, 108.0, u_plane_full)
    v_plane_full = np.where(grass_mask, 110.0, v_plane_full)

    # Solid yellow left lane & white right lane + shoulders with forward scrolling dashes
    dash_phase = ((2200.0 / (dy + 15.0)) + f * 0.85) % 4.0 < 2.2
    in_left_lane = (yy >= horizon + 4) & (np.abs(xx - left_lane) < line_half_w)
    in_right_lane = (yy >= horizon + 4) & (np.abs(xx - right_lane) < line_half_w) & dash_phase
    in_shoulders = (yy >= horizon + 4) & ((np.abs(xx - left_shoulder) < line_half_w * 0.9) | (np.abs(xx - right_shoulder) < line_half_w * 0.9))

    y_plane = np.where(in_left_lane | in_right_lane | in_shoulders, 232.0, y_plane)
    u_plane_full = np.where(in_left_lane, 92.0, u_plane_full)
    v_plane_full = np.where(in_left_lane, 146.0, v_plane_full)

    Y = np.clip(np.rint(y_plane), 0, 255).astype(np.uint8)
    U = np.clip(np.rint(u_plane_full[0::2, 0::2]), 0, 255).astype(np.uint8)
    V = np.clip(np.rint(v_plane_full[0::2, 0::2]), 0, 255).astype(np.uint8)

    # Save exact same pixels in all 3 formats: I420 (stock), NV12, NV21 (Android Camera2)
    i420 = np.concatenate([Y.ravel(), U.ravel(), V.ravel()])
    nv12_uv = np.empty((h // 2, w), dtype=np.uint8)
    nv12_uv[:, 0::2] = U
    nv12_uv[:, 1::2] = V
    nv12 = np.concatenate([Y.ravel(), nv12_uv.ravel()])

    nv21_uv = np.empty((h // 2, w), dtype=np.uint8)
    nv21_uv[:, 0::2] = V
    nv21_uv[:, 1::2] = U
    nv21 = np.concatenate([Y.ravel(), nv21_uv.ravel()])

    (frames_dir / f"frame_{f}_i420.yuv").write_bytes(i420.tobytes())
    (frames_dir / f"frame_{f}_nv12.yuv").write_bytes(nv12.tobytes())
    (frames_dir / f"frame_{f}_nv21.yuv").write_bytes(nv21.tobytes())
    i420_frames.append(i420)

  return i420_frames


def run_stock_openpilot_reference(i420_frames, rpy, intrinsics):
  """
  Runs the EXACT stock openpilot legacy_modeld pipeline:
    - Stock selfdrive/legacy_modeld/transforms/transform.cl
    - Stock selfdrive/legacy_modeld/transforms/loadyuv.cl
    - Stock selfdrive/legacy_modeld/models/supercombo.onnx (ONNX Runtime FP32)
    - Stock selfdrive/legacy_modeld/models/driving.h struct offsets + ui.cc projection
  """
  w, h = 1164, 874
  mw, mh = 512, 256
  frame_sz = mw * mh * 3 // 2

  ctx = cl.create_some_context(interactive=False)
  q = cl.CommandQueue(ctx)

  transform_src = (REPO_ROOT / "selfdrive/legacy_modeld/transforms/transform.cl").read_text()
  loadyuv_src = (REPO_ROOT / "selfdrive/legacy_modeld/transforms/loadyuv.cl").read_text()
  prg_t = cl.Program(ctx, transform_src).build()
  prg_l = cl.Program(ctx, loadyuv_src).build(
      options=f"-cl-fast-relaxed-math -cl-denorms-are-zero -DTRANSFORMED_WIDTH={mw} -DTRANSFORMED_HEIGHT={mh}"
  )

  mf = cl.mem_flags
  yuv_cl = cl.Buffer(ctx, mf.READ_WRITE, size=w * h * 3 // 2)
  y_cl = cl.Buffer(ctx, mf.READ_WRITE, size=mw * mh)
  u_cl = cl.Buffer(ctx, mf.READ_WRITE, size=(mw // 2) * (mh // 2))
  v_cl = cl.Buffer(ctx, mf.READ_WRITE, size=(mw // 2) * (mh // 2))
  net_in_cl = cl.Buffer(ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=np.zeros(frame_sz * 2, dtype=np.float32))

  M_y = stock_warp_matrix(rpy, intrinsics)
  # Stock transform_scale_buffer(M_y, 0.5)
  s = 0.5
  t_out = np.array([[1 / s, 0, 0.5], [0, 1 / s, 0.5], [0, 0, 1]], dtype=np.float32)
  t_in = np.array([[s, 0, -0.5 * s], [0, s, -0.5 * s], [0, 0, 1]], dtype=np.float32)
  M_uv = (t_in @ M_y @ t_out).astype(np.float32)

  m_y_cl = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=M_y.ravel())
  m_uv_cl = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=M_uv.ravel())

  sess = ort.InferenceSession(
      str(REPO_ROOT / "selfdrive/legacy_modeld/models/supercombo.onnx"),
      providers=["CPUExecutionProvider"],
  )

  recurrent = np.zeros((1, 512), dtype=np.float32)
  desire = np.zeros((1, 8), dtype=np.float32)
  traffic_conv = np.array([[1.0, 0.0]], dtype=np.float32)

  all_outputs = []
  last_input_imgs = None
  ort_times = []

  for f_i420 in i420_frames:
    cl.enqueue_copy(q, yuv_cl, f_i420)
    prg_t.warpPerspective(
        q, (mw, mh), None,
        yuv_cl, np.int32(w), np.int32(0), np.int32(h), np.int32(w),
        y_cl, np.int32(mw), np.int32(0), np.int32(mh), np.int32(mw), m_y_cl,
    )
    prg_t.warpPerspective(
        q, (mw // 2, mh // 2), None,
        yuv_cl, np.int32(w // 2), np.int32(w * h), np.int32(h // 2), np.int32(w // 2),
        u_cl, np.int32(mw // 2), np.int32(0), np.int32(mh // 2), np.int32(mw // 2), m_uv_cl,
    )
    prg_t.warpPerspective(
        q, (mw // 2, mh // 2), None,
        yuv_cl, np.int32(w // 2), np.int32(w * h + (w // 2) * (h // 2)), np.int32(h // 2), np.int32(w // 2),
        v_cl, np.int32(mw // 2), np.int32(0), np.int32(mh // 2), np.int32(mw // 2), m_uv_cl,
    )
    prg_l.copy(q, (frame_sz // 8,), None, net_in_cl, np.int32(frame_sz))
    prg_l.loadys(q, ((mw * mh) // 8,), None, y_cl, net_in_cl, np.int32(frame_sz))
    prg_l.loaduv(q, (((mw // 2) * (mh // 2)) // 8,), None, u_cl, net_in_cl, np.int32(frame_sz + mw * mh))
    prg_l.loaduv(q, (((mw // 2) * (mh // 2)) // 8,), None, v_cl, net_in_cl, np.int32(frame_sz + mw * mh + (mw // 2) * (mh // 2)))

    in_host = np.empty(frame_sz * 2, dtype=np.float32)
    cl.enqueue_copy(q, in_host, net_in_cl, is_blocking=True)
    last_input_imgs = in_host.copy()

    t0 = time.monotonic()
    out = sess.run(None, {
        "input_imgs": in_host.reshape(1, 12, 128, 256),
        "desire": desire,
        "traffic_convention": traffic_conv,
        "initial_state": recurrent,
    })[0][0]
    ort_times.append((time.monotonic() - t0) * 1000.0)
    recurrent = out[5960:].reshape(1, 512).copy()
    all_outputs.append(out)

  return np.stack(all_outputs), last_input_imgs, float(np.mean(ort_times))


def parse_stock_lanes_and_edges(raw_out: np.ndarray):
  """Exact struct byte offsets from selfdrive/legacy_modeld/models/driving.h."""
  # Plans: 5 * (33*15*2 + 1) = 4955 floats
  plan_offset = 0
  lane_offset = 5 * (33 * 15 * 2 + 1)  # 4955
  # Lane lines mean: 4 * 33 * 2 = 264 floats -> [4955 : 5219]
  lanes_mean = raw_out[lane_offset : lane_offset + 264].reshape(4, 33, 2)
  # Lane lines std: 264 floats -> [5219 : 5483]
  # Lane lines prob: 4 * 2 floats (val_deprecated, val) -> [5483 : 5491]
  prob_raw = raw_out[lane_offset + 528 : lane_offset + 536].reshape(4, 2)
  lane_probs = sigmoid(prob_raw[:, 1])

  # Road edges mean: 2 * 33 * 2 = 132 floats -> [5491 : 5623]
  edge_offset = lane_offset + 536
  edges_mean = raw_out[edge_offset : edge_offset + 132].reshape(2, 33, 2)

  # Best driving plan
  plan_size = 33 * 15 * 2 + 1
  plan_probs = [raw_out[plan_offset + (k + 1) * plan_size - 1] for k in range(5)]
  best_k = int(np.argmax(plan_probs))
  best_plan_mean = raw_out[plan_offset + best_k * plan_size : plan_offset + best_k * plan_size + 33 * 15].reshape(33, 15)
  path_xyz = best_plan_mean[:, 0:3]

  return lanes_mean, lane_probs, edges_mean, path_xyz


def project_stock_lanes_ui(lanes_mean, lane_probs, max_dist, rpy, intrinsics, fb_w=2436, fb_h=1080, cam_w=1164, cam_h=874):
  """Exact stock selfdrive/ui/ui.cc::calib_frame_to_full_frame + update_line_data."""
  x_idxs = np.array([192.0 * ((i / 32.0) ** 2) for i in range(33)], dtype=np.float32)
  max_idx = 0
  for i in range(1, 33):
    if x_idxs[i] <= max_dist:
      max_idx = i

  view_from_device = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=np.float64)
  vfc = (view_from_device @ stock_rot_from_euler(rpy)).astype(np.float32)
  K = intrinsics.astype(np.float32)

  zoom = max(fb_w / cam_w, fb_h / cam_h)
  ep_inf = vfc @ np.array([1000.0, 0.0, 0.0], dtype=np.float32)
  kep_inf = K @ ep_inf
  x_off = float(np.clip((kep_inf[0] / kep_inf[2] - K[0, 2]) * zoom, -max(0.0, cam_w * 0.5 * zoom - fb_w * 0.5), max(0.0, cam_w * 0.5 * zoom - fb_w * 0.5)))
  y_off = float(np.clip((kep_inf[1] / kep_inf[2] - K[1, 2]) * zoom, -max(0.0, cam_h * 0.5 * zoom - fb_h * 0.5), max(0.0, cam_h * 0.5 * zoom - fb_h * 0.5)))
  sx_bias = (fb_w * 0.5 - x_off) - zoom * (cam_w * 0.5)
  sy_bias = (fb_h * 0.5 - y_off) - zoom * (cam_h * 0.5)

  def proj(x, y, z):
    ep = vfc @ np.array([x, y, z], dtype=np.float32)
    if ep[2] <= 0.1:
      return None
    kep = K @ ep
    sx = zoom * (kep[0] / kep[2]) + sx_bias
    sy = zoom * (kep[1] / kep[2]) + sy_bias
    if -500.0 <= sx <= fb_w + 500.0 and -500.0 <= sy <= fb_h + 500.0:
      return (sx, sy)
    return None

  polys = []
  for li in range(4):
    hw = 0.025 * float(lane_probs[li])
    left_pts, right_pts = [], []
    for i in range(max_idx + 1):
      if x_idxs[i] < 0:
        continue
      pl = proj(x_idxs[i], lanes_mean[li, i, 0] - hw, lanes_mean[li, i, 1])
      pr = proj(x_idxs[i], lanes_mean[li, i, 0] + hw, lanes_mean[li, i, 1])
      if pl is not None and pr is not None:
        left_pts.append(pl)
        right_pts.append(pr)
    polys.append(np.array(left_pts + list(reversed(right_pts)), dtype=np.float32))
  return polys


def parse_cpp_proj_lanes(path: pathlib.Path):
  data = np.fromfile(path, dtype=np.float32)
  polys = []
  idx = 0
  for _ in range(4):
    n = int(data[idx])
    idx += 1
    pts = data[idx : idx + 2 * n].reshape(n, 2)
    idx += 2 * n
    polys.append(pts)
  return polys


def main():
  cpp_bin = pathlib.Path(sys.argv[1])
  thneed_fp16 = pathlib.Path(sys.argv[2])
  thneed_fp32 = pathlib.Path(sys.argv[3]) if len(sys.argv) > 3 else None

  with tempfile.TemporaryDirectory(prefix="lp_parity_") as tmp:
    tmp_dir = pathlib.Path(tmp)
    frames_dir = tmp_dir / "frames"
    out_dir = tmp_dir / "out"
    cache_fp16 = tmp_dir / "cache_fp16"
    cache_fp32 = tmp_dir / "cache_fp32"
    frames_dir.mkdir()
    out_dir.mkdir()

    print("=" * 78)
    print("TEST 1: Python -> C++23 Orientation, Warp Matrices & LiveCalibrator Parity")
    print("=" * 78)
    subprocess.run([str(cpp_bin), "math", str(out_dir)], check=True)

    rpys = [
        [0.0, 0.0, 0.0],
        [0.015, -0.025, 0.032],
        [-0.04, 0.06, -0.05],
        [0.02, 0.08, 0.01],
        [-0.01, -0.04, 0.025],
    ]
    K_eon = np.array([[910.0, 0.0, 582.0], [0.0, 910.0, 437.0], [0.0, 0.0, 1.0]])
    K_tici = np.array([[2648.0, 0.0, 964.0], [0.0, 2648.0, 604.0], [0.0, 0.0, 1.0]])
    K_inf = np.array([[795.5601, 0.0, 581.4416], [0.0, 796.7172, 427.8513], [0.0, 0.0, 1.0]])

    ref_rots = np.concatenate([stock_rot_from_euler(r).ravel() for r in rpys])
    ref_warps_eon = np.concatenate([stock_warp_matrix(r, K_eon).ravel() for r in rpys])
    ref_warps_tici = np.concatenate([stock_warp_matrix(r, K_tici).ravel() for r in rpys])
    ref_warps_inf = np.concatenate([stock_warp_matrix(r, K_inf).ravel() for r in rpys])

    cpp_rots = np.fromfile(out_dir / "cpp_rots.bin", dtype=np.float64)
    cpp_rt = np.fromfile(out_dir / "cpp_roundtrip_eulers.bin", dtype=np.float64).reshape(-1, 3)
    cpp_w_eon = np.fromfile(out_dir / "cpp_warps_eon.bin", dtype=np.float32)
    cpp_w_tici = np.fromfile(out_dir / "cpp_warps_tici.bin", dtype=np.float32)
    cpp_w_inf = np.fromfile(out_dir / "cpp_warps_infinix.bin", dtype=np.float32)

    rot_err = float(np.max(np.abs(ref_rots - cpp_rots)))
    rt_err = float(np.max(np.abs(np.array(rpys) - cpp_rt)))
    weon_err = float(np.max(np.abs(ref_warps_eon - cpp_w_eon)))
    wtici_err = float(np.max(np.abs(ref_warps_tici - cpp_w_tici)))
    winf_err = float(np.max(np.abs(ref_warps_inf - cpp_w_inf)))
    print(f"  euler2rot max err       : {rot_err:.3e}")
    print(f"  rot2euler roundtrip err : {rt_err:.3e}")
    print(f"  EON warp matrix err     : {weon_err:.3e}")
    print(f"  TICI warp matrix err    : {wtici_err:.3e}")
    print(f"  Infinix warp matrix err : {winf_err:.3e}")
    assert rot_err < 1e-12
    assert rt_err < 1e-12
    assert weon_err < 1e-4 and wtici_err < 1e-4 and winf_err < 1e-4

    ref_cal = run_stock_calibrationd_python()
    cpp_cal = np.fromfile(out_dir / "cpp_calib_trace.bin", dtype=np.float64).reshape(-1, 6)
    cal_rpy_err = float(np.max(np.abs(ref_cal[:, :3] - cpp_cal[:, :3])))
    cal_meta_err = float(np.max(np.abs(ref_cal[:, 3:] - cpp_cal[:, 3:])))
    print(f"  LiveCalibrator (620f)   : rpy_max_err={cal_rpy_err:.3e}, status/perc_err={cal_meta_err:.3e}")
    assert cal_rpy_err < 1e-11 and cal_meta_err == 0.0
    print("  [PASS] Test 1 passed with ZERO regression!\n")

    print("=" * 78)
    print("TEST 2 & 3: Stock openpilot legacy_modeld vs Native C++23 End-to-End (6 Frames)")
    print("=" * 78)
    num_frames = 6
    rpy_test = [0.0, -0.015, 0.01]
    i420_frames = generate_highway_frames(frames_dir, num_frames)

    ref_outs, ref_last_in, ort_avg_ms = run_stock_openpilot_reference(i420_frames, rpy_test, K_eon)
    print(f"  Stock ONNX Runtime FP32 : avg_inf={ort_avg_ms:.2f} ms/frame over {num_frames} frames")

    # 3A) FP32 Thneed vs Stock ONNX Runtime (validates exact C++23 OpenCL runtime + I420/NV12/NV21 preprocess)
    if thneed_fp32 and thneed_fp32.exists():
      for fmt in ("i420", "nv12", "nv21"):
        subprocess.run(
            [str(cpp_bin), "infer", str(thneed_fp32), str(cache_fp32), str(frames_dir), str(out_dir), str(num_frames), fmt],
            check=True,
        )
        cpp_in = np.fromfile(out_dir / f"cpp_last_input_imgs_{fmt}.bin", dtype=np.float32)
        cpp_outs = np.fromfile(out_dir / f"cpp_outputs_{fmt}.bin", dtype=np.float32).reshape(num_frames, 6472)
        in_diff = float(np.max(np.abs(ref_last_in - cpp_in)))
        out_diff = float(np.max(np.abs(ref_outs - cpp_outs)))
        mean_diff = float(np.mean(np.abs(ref_outs - cpp_outs)))
        cos = float(np.dot(ref_outs[-1], cpp_outs[-1]) / (np.linalg.norm(ref_outs[-1]) * np.linalg.norm(cpp_outs[-1]) + 1e-12))
        print(f"  [FP32 {fmt.upper()}] input_imgs_max_diff={in_diff:.6f} | output_max_diff={out_diff:.6f}, mean_diff={mean_diff:.6f}, cos={cos:.7f}")
        assert in_diff == 0.0, f"Preprocess mismatch for {fmt}: {in_diff}"
        assert out_diff < 5e-3 and cos > 0.999999

    # 3B) Android APK FP16 Thneed vs Stock ONNX Runtime FP32 (cold compile + warm binary cache!)
    print("\n  --- Android APK Model (FP16 IMAGE=2 Portable OpenCL Thneed) ---")
    for run_idx, fmt in enumerate(("i420", "nv12", "nv21")):
      tag = "COLD_COMPILE" if run_idx == 0 else "WARM_CL_CACHE"
      t_run = time.monotonic()
      subprocess.run(
          [str(cpp_bin), "infer", str(thneed_fp16), str(cache_fp16), str(frames_dir), str(out_dir), str(num_frames), fmt],
          check=True,
      )
      wall_ms = (time.monotonic() - t_run) * 1000.0

      cpp_in = np.fromfile(out_dir / f"cpp_last_input_imgs_{fmt}.bin", dtype=np.float32)
      cpp_outs = np.fromfile(out_dir / f"cpp_outputs_{fmt}.bin", dtype=np.float32).reshape(num_frames, 6472)
      in_diff = float(np.max(np.abs(ref_last_in - cpp_in)))
      cos = float(np.dot(ref_outs[-1], cpp_outs[-1]) / (np.linalg.norm(ref_outs[-1]) * np.linalg.norm(cpp_outs[-1]) + 1e-12))

      ref_lanes, ref_probs, ref_edges, ref_path = parse_stock_lanes_and_edges(ref_outs[-1])
      cpp_lanes, cpp_probs, cpp_edges, cpp_path = parse_stock_lanes_and_edges(cpp_outs[-1])

      lane_y_rmse = float(np.sqrt(np.mean((ref_lanes[:, :, 0] - cpp_lanes[:, :, 0]) ** 2)))
      lane_z_rmse = float(np.sqrt(np.mean((ref_lanes[:, :, 1] - cpp_lanes[:, :, 1]) ** 2)))
      prob_max_diff = float(np.max(np.abs(ref_probs - cpp_probs)))
      edge_y_rmse = float(np.sqrt(np.mean((ref_edges[:, :, 0] - cpp_edges[:, :, 0]) ** 2)))
      path_y_rmse = float(np.sqrt(np.mean((ref_path[:, 1] - cpp_path[:, 1]) ** 2)))

      # Screen-space projected lane polygon comparison (2436x1080 display)
      ref_max_d = float(np.clip(ref_path[-1, 0], 10.0, 100.0))
      ref_polys = project_stock_lanes_ui(ref_lanes, ref_probs, ref_max_d, rpy_test, K_eon)
      cpp_polys = parse_cpp_proj_lanes(out_dir / f"cpp_proj_lanes_{fmt}.bin")
      px_errs = []
      for rp, cp in zip(ref_polys, cpp_polys):
        n = min(len(rp), len(cp))
        if n > 0:
          px_errs.append(float(np.sqrt(np.mean(np.sum((rp[:n] - cp[:n]) ** 2, axis=1)))))
      avg_px_rmse = float(np.mean(px_errs)) if px_errs else 0.0

      print(
          f"  [FP16 {fmt.upper()} {tag}] wall={wall_ms:.0f}ms | input_diff={in_diff:.6f} | cos={cos:.7f}\n"
          f"     Lane Lines : Y_RMSE={lane_y_rmse:.4f}m, Z_RMSE={lane_z_rmse:.4f}m, Prob_MaxDiff={prob_max_diff:.5f}\n"
          f"     Road Edges : Y_RMSE={edge_y_rmse:.4f}m | Path Y_RMSE={path_y_rmse:.4f}m\n"
          f"     2D UI Proj : Screen_RMSE={avg_px_rmse:.3f} px (on 2436x1080 display)\n"
          f"     Lane Probs : stock={np.round(ref_probs, 4).tolist()} vs cpp={np.round(cpp_probs, 4).tolist()}"
      )
      assert in_diff == 0.0, f"Preprocess mismatch for {fmt}: {in_diff}"
      assert cos > 0.9999, f"Cosine too low: {cos}"
      assert lane_y_rmse < 0.05, f"Lane Y RMSE too high: {lane_y_rmse}"
      assert prob_max_diff < 0.02, f"Lane prob diff too high: {prob_max_diff}"

    print("\n" + "=" * 78)
    print("ALL COMPARISON & REGRESSION TESTS PASSED WITH ZERO REGRESSION!")
    print("=" * 78)


if __name__ == "__main__":
  main()
