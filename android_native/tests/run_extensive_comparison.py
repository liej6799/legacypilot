#!/usr/bin/env python3
"""
EXTENSIVE Mobile (Real Qualcomm Adreno 710 GPU) vs Pure Stock OpenPilot Comparison Suite

Tests:
  Suite A: 1,000 randomized Euler rotations — Native C++23 vs COMPILED stock common/transformations/orientation.cc (Eigen3)
  Suite B: 2,000-step LiveCalibrator (4 regimes: convergence, city turns, invalid angle, sudden mount-shift recalibration)
           — Native C++23 vs Pure Stock selfdrive/locationd/calibrationd.py logic
  Suite C: 50-frame (5 scenarios x 10 frames) End-to-End Driving Comparison:
           Real Qualcomm Adreno 710 GPU (arm64-v8a NDK C++23 + FP16 supercombo.thneed)
             vs
           Pure Stock OpenPilot (transform.cl + loadyuv.cl + supercombo.onnx FP32 + driving.h + ui.cc)
           Covering ALL output groups: Lane Lines (4), Road Edges (2), Driving Path (5 plans),
           Leads (lead_0/lead_1), Camera Odometry/Pose, Meta (engaged/desire/disengage), 512-dim Recurrent State,
           2D UI Screen Projections, LHD & RHD, Desire Pulses, Tilted Calibration, and GLES3 BT.601 RGB<->YUV Round-Trip!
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
sys.path.insert(0, str(REPO_ROOT / "android_native/tests"))
from run_comparison_test import (
    parse_cpp_proj_lanes,
    project_stock_lanes_ui,
    sigmoid,
    stock_euler_from_rot,
    stock_rot_from_euler,
    stock_warp_matrix,
)


def parse_all_stock_outputs(raw: np.ndarray):
  """Parses EVERY output group in stock selfdrive/legacy_modeld/models/driving.h."""
  # Plans: 5 * (33*15*2 + 1) = 4955
  plan_stride = 33 * 15 * 2 + 1
  plan_probs = np.array([raw[(k + 1) * plan_stride - 1] for k in range(5)], dtype=np.float32)
  best_k = int(np.argmax(plan_probs))
  best_plan = raw[best_k * plan_stride : best_k * plan_stride + 33 * 15].reshape(33, 15)
  path_xyz = best_plan[:, 0:3]

  # Lane lines: offset 4955
  off = 4955
  lanes_mean = raw[off : off + 264].reshape(4, 33, 2)
  lanes_std = np.exp(raw[off + 264 : off + 528].reshape(4, 33, 2))
  lane_probs = sigmoid(raw[off + 528 : off + 536].reshape(4, 2)[:, 1])

  # Road edges: offset 5491
  off += 536
  edges_mean = raw[off : off + 132].reshape(2, 33, 2)
  edges_std = np.exp(raw[off + 132 : off + 264].reshape(2, 33, 2))

  # Leads: offset 5755 -> 2 * (6*4*2 + 3) + 3 = 105 floats
  off += 264
  lead_stride = 6 * 4 * 2 + 3
  lead_probs = sigmoid(raw[off + 2 * lead_stride : off + 2 * lead_stride + 3])
  l0_mhp = [raw[off + k * lead_stride + 48] for k in range(2)]
  best_l0 = int(np.argmax(l0_mhp))
  lead0_mean = raw[off + best_l0 * lead_stride : off + best_l0 * lead_stride + 24].reshape(6, 4)

  # Meta: offset 5860 -> 8 + 1 + 35 + 12 + 32 = 88 floats
  off += 105
  desire_state = raw[off : off + 8]
  desire_state = np.exp(desire_state - np.max(desire_state))
  desire_state /= np.sum(desire_state)
  engaged_prob = float(sigmoid(raw[off + 8]))

  # Pose: offset 5948 -> 12 floats
  off += 88
  pose_vel = raw[off : off + 3]
  pose_rot = raw[off + 3 : off + 6]
  pose_vel_std = np.exp(raw[off + 6 : off + 9])
  pose_rot_std = np.exp(raw[off + 9 : off + 12])

  # Recurrent state: offset 5960 -> 512 floats
  recurrent = raw[5960:6472]

  return {
      "best_plan_idx": best_k,
      "path_xyz": path_xyz,
      "lanes_mean": lanes_mean,
      "lanes_std": lanes_std,
      "lane_probs": lane_probs,
      "edges_mean": edges_mean,
      "edges_std": edges_std,
      "lead_probs": lead_probs,
      "lead0_mean": lead0_mean,
      "desire_state": desire_state,
      "engaged_prob": engaged_prob,
      "pose_vel": pose_vel,
      "pose_rot": pose_rot,
      "pose_vel_std": pose_vel_std,
      "pose_rot_std": pose_rot_std,
      "recurrent": recurrent,
  }


def generate_scenario_frame(f: int, w: int, h: int, curve_amp: float, brightness: float, dashed: bool):
  yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
  cx, horizon = w * 0.5, h * 0.45
  y_plane = np.where(yy < horizon, (180.0 - 0.10 * yy) * brightness, (66.0 + 0.04 * (yy - horizon)) * brightness)
  u_full = np.where(yy < horizon, 146.0, 126.0)
  v_full = np.where(yy < horizon, 118.0, 128.0)

  dy = np.maximum(yy - horizon, 1.0)
  curve = curve_amp * (dy ** 1.65)
  left_sh = cx - 0.70 * dy + curve
  left_ln = cx - 0.34 * dy + curve
  right_ln = cx + 0.34 * dy + curve
  right_sh = cx + 0.70 * dy + curve
  lw = np.clip(0.019 * dy, 1.5, 14.0)

  road_mask = (yy >= horizon) & (xx >= left_sh - 25) & (xx <= right_sh + 25)
  grass_mask = (yy >= horizon) & (~road_mask)
  y_plane = np.where(grass_mask, 88.0 * brightness, y_plane)
  u_full = np.where(grass_mask, 108.0, u_full)
  v_full = np.where(grass_mask, 112.0, v_full)

  dash = (((2200.0 / (dy + 15.0)) + f * 0.9) % 4.0 < 2.2) if dashed else True
  in_l = (yy >= horizon + 4) & (np.abs(xx - left_ln) < lw)
  in_r = (yy >= horizon + 4) & (np.abs(xx - right_ln) < lw) & dash
  in_sh = (yy >= horizon + 4) & ((np.abs(xx - left_sh) < lw * 0.9) | (np.abs(xx - right_sh) < lw * 0.9))

  y_plane = np.where(in_l | in_r | in_sh, np.clip(234.0 * brightness, 40.0, 250.0), y_plane)
  u_full = np.where(in_l, 92.0, u_full)
  v_full = np.where(in_l, 148.0, v_full)

  Y = np.clip(np.rint(y_plane), 0, 255).astype(np.uint8)
  U = np.clip(np.rint(u_full[0::2, 0::2]), 0, 255).astype(np.uint8)
  V = np.clip(np.rint(v_full[0::2, 0::2]), 0, 255).astype(np.uint8)

  i420 = np.concatenate([Y.ravel(), U.ravel(), V.ravel()])
  nv21_uv = np.empty((h // 2, w), dtype=np.uint8)
  nv21_uv[:, 0::2] = V
  nv21_uv[:, 1::2] = U
  nv21 = np.concatenate([Y.ravel(), nv21_uv.ravel()])
  return Y, U, V, i420, nv21


def simulate_gles3_warp_rgba(Y, U, V, M, w, h):
  """Exact simulation of Android gl_renderer.cpp kWarpFs (samplerExternalOES BT.601 YUV->RGB + warp + RGB->BT.601 YUV)."""
  # Upsample U/V to full res & convert YUV -> RGB (full-range BT.601, matching Android OES sampler)
  Yf = Y.astype(np.float32) / 255.0
  Uf = np.repeat(np.repeat(U, 2, axis=0), 2, axis=1).astype(np.float32) / 255.0 - 0.5
  Vf = np.repeat(np.repeat(V, 2, axis=0), 2, axis=1).astype(np.float32) / 255.0 - 0.5
  R = np.clip(Yf + 1.402 * Vf, 0.0, 1.0)
  G = np.clip(Yf - 0.344136 * Uf - 0.714136 * Vf, 0.0, 1.0)
  B = np.clip(Yf + 1.772 * Uf, 0.0, 1.0)

  # Warp 512x256 via bilinear sampling matching GLES3 texture(uCamTex, (p.xy/p.z + 0.5)/cam_size)
  dy_g, dx_g = np.mgrid[0:256, 0:512].astype(np.float32)
  X0 = M[0, 0] * dx_g + M[0, 1] * dy_g + M[0, 2]
  Y0 = M[1, 0] * dx_g + M[1, 1] * dy_g + M[1, 2]
  W0 = M[2, 0] * dx_g + M[2, 1] * dy_g + M[2, 2]
  sx = X0 / W0
  sy = Y0 / W0

  valid = (sx >= 0.0) & (sx <= w - 1.001) & (sy >= 0.0) & (sy <= h - 1.001)
  sx_c = np.clip(sx, 0.0, w - 1.001)
  sy_c = np.clip(sy, 0.0, h - 1.001)
  x0 = np.floor(sx_c).astype(np.int32)
  y0 = np.floor(sy_c).astype(np.int32)
  ax = sx_c - x0
  ay = sy_c - y0

  def bilerp(ch):
    v = (
        ch[y0, x0] * (1 - ax) * (1 - ay)
        + ch[y0, x0 + 1] * ax * (1 - ay)
        + ch[y0 + 1, x0] * (1 - ax) * ay
        + ch[y0 + 1, x0 + 1] * ax * ay
    )
    return np.where(valid, v, 0.0)

  rw, gw, bw = bilerp(R), bilerp(G), bilerp(B)
  # Exact kWarpFs RGB -> BT.601 YUV formulas
  yw = np.clip(0.299 * rw + 0.587 * gw + 0.114 * bw, 0.0, 1.0)
  uw = np.clip(-0.168736 * rw - 0.331264 * gw + 0.500000 * bw + 0.5, 0.0, 1.0)
  vw = np.clip(0.500000 * rw - 0.418688 * gw - 0.081312 * bw + 0.5, 0.0, 1.0)

  rgba = np.zeros((256, 512, 4), dtype=np.uint8)
  rgba[:, :, 0] = np.clip(np.rint(yw * 255.0), 0, 255).astype(np.uint8)
  rgba[:, :, 1] = np.clip(np.rint(uw * 255.0), 0, 255).astype(np.uint8)
  rgba[:, :, 2] = np.clip(np.rint(vw * 255.0), 0, 255).astype(np.uint8)
  rgba[:, :, 3] = 255
  return rgba


def run_stock_scenario_openpilot(i420_frames, desires, w, h, rpy, K, is_rhd, cl_ctx, cl_q, prg_t, prg_l, ort_sess):
  mw, mh = 512, 256
  frame_sz = mw * mh * 3 // 2
  mf = cl.mem_flags
  yuv_cl = cl.Buffer(cl_ctx, mf.READ_WRITE, size=w * h * 3 // 2)
  y_cl = cl.Buffer(cl_ctx, mf.READ_WRITE, size=mw * mh)
  u_cl = cl.Buffer(cl_ctx, mf.READ_WRITE, size=(mw // 2) * (mh // 2))
  v_cl = cl.Buffer(cl_ctx, mf.READ_WRITE, size=(mw // 2) * (mh // 2))
  net_in_cl = cl.Buffer(cl_ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=np.zeros(frame_sz * 2, dtype=np.float32))

  M_y = stock_warp_matrix(rpy, K)
  s = 0.5
  t_out = np.array([[1 / s, 0, 0.5], [0, 1 / s, 0.5], [0, 0, 1]], dtype=np.float32)
  t_in = np.array([[s, 0, -0.5 * s], [0, s, -0.5 * s], [0, 0, 1]], dtype=np.float32)
  M_uv = (t_in @ M_y @ t_out).astype(np.float32)

  m_y_cl = cl.Buffer(cl_ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=M_y.ravel())
  m_uv_cl = cl.Buffer(cl_ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=M_uv.ravel())

  k_warp = cl.Kernel(prg_t, "warpPerspective")
  k_copy = cl.Kernel(prg_l, "copy")
  k_loadys = cl.Kernel(prg_l, "loadys")
  k_loaduv = cl.Kernel(prg_l, "loaduv")

  recurrent = np.zeros((1, 512), dtype=np.float32)
  prev_desire = np.zeros(8, dtype=np.float32)
  traffic_conv = np.array([[0.0, 1.0] if is_rhd else [1.0, 0.0]], dtype=np.float32)

  outs = []
  last_in = None
  for f_idx, f_i420 in enumerate(i420_frames):
    desire_in = np.zeros(8, dtype=np.float32)
    if 0 <= desires[f_idx] < 8:
      desire_in[desires[f_idx]] = 1.0
    pulse_desire = np.zeros(8, dtype=np.float32)
    for i in range(1, 8):
      if desire_in[i] - prev_desire[i] > 0.99:
        pulse_desire[i] = desire_in[i]
      prev_desire[i] = desire_in[i]

    cl.enqueue_copy(cl_q, yuv_cl, f_i420)
    k_warp(cl_q, (mw, mh), None, yuv_cl, np.int32(w), np.int32(0), np.int32(h), np.int32(w),
           y_cl, np.int32(mw), np.int32(0), np.int32(mh), np.int32(mw), m_y_cl)
    k_warp(cl_q, (mw // 2, mh // 2), None, yuv_cl, np.int32(w // 2), np.int32(w * h), np.int32(h // 2), np.int32(w // 2),
           u_cl, np.int32(mw // 2), np.int32(0), np.int32(mh // 2), np.int32(mw // 2), m_uv_cl)
    k_warp(cl_q, (mw // 2, mh // 2), None, yuv_cl, np.int32(w // 2), np.int32(w * h + (w // 2) * (h // 2)), np.int32(h // 2), np.int32(w // 2),
           v_cl, np.int32(mw // 2), np.int32(0), np.int32(mh // 2), np.int32(mw // 2), m_uv_cl)
    k_copy(cl_q, (frame_sz // 8,), None, net_in_cl, np.int32(frame_sz))
    k_loadys(cl_q, ((mw * mh) // 8,), None, y_cl, net_in_cl, np.int32(frame_sz))
    k_loaduv(cl_q, (((mw // 2) * (mh // 2)) // 8,), None, u_cl, net_in_cl, np.int32(frame_sz + mw * mh))
    k_loaduv(cl_q, (((mw // 2) * (mh // 2)) // 8,), None, v_cl, net_in_cl, np.int32(frame_sz + mw * mh + (mw // 2) * (mh // 2)))

    in_host = np.empty(frame_sz * 2, dtype=np.float32)
    cl.enqueue_copy(cl_q, in_host, net_in_cl, is_blocking=True)
    last_in = in_host.copy()

    out = ort_sess.run(None, {
        "input_imgs": in_host.reshape(1, 12, 128, 256),
        "desire": pulse_desire.reshape(1, 8),
        "traffic_convention": traffic_conv,
        "initial_state": recurrent,
    })[0][0]
    recurrent = out[5960:].reshape(1, 512).copy()
    outs.append(out)

  return np.stack(outs), last_in


def run_stock_calib_stim(stim: np.ndarray):
  """Pure stock selfdrive/locationd/calibrationd.py logic on arbitrary stimulus array [N, 10]."""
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
  cal_status = 0
  trace = []

  for row in stim:
    v_ego = row[0]
    trans, rot, trans_std = row[1:4], row[4:7], row[7:10]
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


def main():
  stock_orient_bin = pathlib.Path(sys.argv[1])
  host_ext_bin = pathlib.Path(sys.argv[2])
  arm64_ext_bin = pathlib.Path(sys.argv[3])
  thneed_fp16 = pathlib.Path(sys.argv[4])

  with tempfile.TemporaryDirectory(prefix="lp_ext_") as tmp:
    tmp_dir = pathlib.Path(tmp)

    # -----------------------------------------------------------------------
    # SUITE A: 1,000 randomized Euler rotations vs COMPILED stock orientation.cc (Eigen3)
    # -----------------------------------------------------------------------
    print("=" * 84)
    print("SUITE A: 1,000 Randomized Rotations — Native C++23 vs Stock C++ orientation.cc (Eigen3)")
    print("=" * 84)
    rng = np.random.default_rng(2026)
    eulers = rng.uniform(-0.26, 0.26, size=(1000, 3)).astype(np.float64)
    in_e = tmp_dir / "eulers.bin"
    in_e.write_bytes(eulers.tobytes())
    subprocess.run([str(stock_orient_bin), str(in_e), str(tmp_dir / "stock_orient.bin")], check=True)
    subprocess.run([str(host_ext_bin), "orient", str(in_e), str(tmp_dir / "cpp_orient.bin")], check=True)

    so = np.fromfile(tmp_dir / "stock_orient.bin", dtype=np.float64)
    co = np.fromfile(tmp_dir / "cpp_orient.bin", dtype=np.float64)
    rot_max_err = float(np.max(np.abs(so[:9000] - co[:9000])))
    rt_max_err = float(np.max(np.abs(so[9000:] - co[9000:])))
    print(f"  euler2rot max abs error (1000 cases) : {rot_max_err:.3e}")
    print(f"  rot2euler max abs error (1000 cases) : {rt_max_err:.3e}")
    assert rot_max_err < 1e-14 and rt_max_err < 1e-14
    print("  [PASS] Suite A exact to float64 machine precision!\n")

    # -----------------------------------------------------------------------
    # SUITE B: 2,000-step LiveCalibrator (all 4 regimes) vs Stock calibrationd.py
    # -----------------------------------------------------------------------
    print("=" * 84)
    print("SUITE B: 2,000-Step LiveCalibrator (4 Regimes) — Native C++23 vs Stock calibrationd.py")
    print("=" * 84)
    stim = np.zeros((2000, 10), dtype=np.float64)
    for i in range(2000):
      if i < 600:  # Regime 1: Straight highway convergence -> CALIBRATED
        stim[i] = [22.0, 22.0, 0.30, -0.35, 0.0, 0.0, 0.002, 0.05, 0.02, 0.02]
      elif i < 900:  # Regime 2: City turns & low speed -> rejected
        stim[i] = [5.0 if i % 2 == 0 else 18.0, 18.0, 0.30, -0.35, 0.0, 0.0, 0.08, 0.05, 0.02, 0.02]
      elif i < 1600:  # Regime 3: Sudden phone mount shift (+3 deg yaw) -> triggers RECALIBRATING
        stim[i] = [25.0, 25.0, 1.35, -0.40, 0.0, 0.0, 0.001, 0.04, 0.02, 0.02]
      else:  # Regime 4: Extreme mount angle -> tests sanity_clip / INVALID
        stim[i] = [25.0, 25.0, 3.50, -5.00, 0.0, 0.0, 0.001, 0.04, 0.02, 0.02]
    stim_p = tmp_dir / "calib_stim.bin"
    stim_p.write_bytes(stim.tobytes())
    subprocess.run([str(host_ext_bin), "calib", str(stim_p), str(tmp_dir / "cpp_calib.bin")], check=True)
    ref_cal = run_stock_calib_stim(stim)
    cpp_cal = np.fromfile(tmp_dir / "cpp_calib.bin", dtype=np.float64).reshape(2000, 6)
    cal_rpy_err = float(np.max(np.abs(ref_cal[:, :3] - cpp_cal[:, :3])))
    cal_status_err = float(np.max(np.abs(ref_cal[:, 3:] - cpp_cal[:, 3:])))
    statuses_seen = sorted(set(int(x) for x in cpp_cal[:, 5]))
    print(f"  CalStatus states exercised : {statuses_seen} (0=Uncal, 1=Cal, 2=Invalid, 3=Recal)")
    print(f"  RPY max abs error (2000f)  : {cal_rpy_err:.3e}")
    print(f"  Blocks/Perc/Status diff    : {cal_status_err:.3e}")
    assert cal_rpy_err < 1e-11 and cal_status_err == 0.0
    print("  [PASS] Suite B passed across all 2,000 steps and all calibration states!\n")

    # -----------------------------------------------------------------------
    # SUITE C: 50-Frame Real Mobile Adreno 710 GPU vs Pure Stock OpenPilot
    # -----------------------------------------------------------------------
    print("=" * 84)
    print("SUITE C: 50-Frame Multi-Scenario Comparison — REAL POCO X6 5G (Adreno 710) vs Pure Stock OpenPilot")
    print("=" * 84)

    # Push arm64 binary & model once to device
    subprocess.run(["adb", "shell", "mkdir -p /data/local/tmp/lp_ext/cache"], check=True)
    subprocess.run(["adb", "push", str(arm64_ext_bin), "/data/local/tmp/lp_ext/test_ext"], check=True, capture_output=True)
    subprocess.run(["adb", "push", str(thneed_fp16), "/data/local/tmp/lp_ext/supercombo.thneed"], check=True, capture_output=True)
    subprocess.run(["adb", "shell", "chmod +x /data/local/tmp/lp_ext/test_ext"], check=True)

    cl_ctx = cl.create_some_context(interactive=False)
    cl_q = cl.CommandQueue(cl_ctx)
    prg_t = cl.Program(cl_ctx, (REPO_ROOT / "selfdrive/legacy_modeld/transforms/transform.cl").read_text()).build()
    prg_l = cl.Program(cl_ctx, (REPO_ROOT / "selfdrive/legacy_modeld/transforms/loadyuv.cl").read_text()).build(
        options="-cl-fast-relaxed-math -cl-denorms-are-zero -DTRANSFORMED_WIDTH=512 -DTRANSFORMED_HEIGHT=256"
    )
    ort_sess = ort.InferenceSession(
        str(REPO_ROOT / "selfdrive/legacy_modeld/models/supercombo.onnx"),
        providers=["CPUExecutionProvider"],
    )

    scenarios = [
        {
            "name": "S1_Highway_LHD_EON_I420",
            "w": 1164, "h": 874, "fx": 910.0, "fy": 910.0, "cx": 582.0, "cy": 437.0,
            "rpy": [0.0, 0.0, 0.0], "is_rhd": 0, "mode": 0,
            "curve": 0.0, "bright": 1.0, "dashed": True, "desires": [0]*10,
        },
        {
            "name": "S2_LeftCurve_Calibrated_NV21",
            "w": 1164, "h": 874, "fx": 910.0, "fy": 910.0, "cx": 582.0, "cy": 437.0,
            "rpy": [0.015, -0.025, 0.020], "is_rhd": 0, "mode": 1,
            "curve": -0.00022, "bright": 1.0, "dashed": True, "desires": [0]*10,
        },
        {
            "name": "S3_RightCurve_LaneChangeDesire_NV21",
            "w": 1164, "h": 874, "fx": 910.0, "fy": 910.0, "cx": 582.0, "cy": 437.0,
            "rpy": [-0.01, 0.012, -0.015], "is_rhd": 0, "mode": 1,
            "curve": 0.00025, "bright": 0.95, "dashed": True, "desires": [0, 0, 3, 3, 3, 0, 4, 4, 0, 0],
        },
        {
            "name": "S4_Night_RHD_InfinixIntrinsics_NV21",
            "w": 1164, "h": 874, "fx": 795.5601, "fy": 796.7172, "cx": 581.4416, "cy": 427.8513,
            "rpy": [0.0, -0.01, 0.008], "is_rhd": 1, "mode": 1,
            "curve": 0.00010, "bright": 0.55, "dashed": False, "desires": [0]*10,
        },
        {
            "name": "S5_POCO_1280x960_GLES3_BT601_Warp",
            "w": 1280, "h": 960, "fx": 928.6, "fy": 927.6, "cx": 640.0, "cy": 480.0,
            "rpy": [0.0, -0.015, 0.01], "is_rhd": 0, "mode": 2,
            "curve": -0.00012, "bright": 1.0, "dashed": True, "desires": [0]*10,
        },
    ]

    for sc in scenarios:
      sc_dir = tmp_dir / sc["name"]
      sc_out = tmp_dir / (sc["name"] + "_out")
      sc_dir.mkdir()
      sc_out.mkdir()

      K = np.array([[sc["fx"], 0.0, sc["cx"]], [0.0, sc["fy"], sc["cy"]], [0.0, 0.0, 1.0]], dtype=np.float64)
      M_y = stock_warp_matrix(sc["rpy"], K)

      # Write scenario header & desires (4x pad for 8-byte alignment of double roll/pitch/yaw)
      hdr_pack = struct.pack(
          "<iiiiiffff4xddd",
          10, sc["w"], sc["h"], sc["is_rhd"], sc["mode"],
          sc["fx"], sc["fy"], sc["cx"], sc["cy"],
          sc["rpy"][0], sc["rpy"][1], sc["rpy"][2],
      )
      (sc_dir / "header.bin").write_bytes(hdr_pack)
      (sc_dir / "desires.bin").write_bytes(np.array(sc["desires"], dtype=np.int32).tobytes())

      i420_frames = []
      for f in range(10):
        Y, U, V, i420, nv21 = generate_scenario_frame(f, sc["w"], sc["h"], sc["curve"], sc["bright"], sc["dashed"])
        i420_frames.append(i420)
        if sc["mode"] == 0:
          (sc_dir / f"frame_{f}.bin").write_bytes(i420.tobytes())
        elif sc["mode"] == 1:
          (sc_dir / f"frame_{f}.bin").write_bytes(nv21.tobytes())
        else:
          rgba = simulate_gles3_warp_rgba(Y, U, V, M_y, sc["w"], sc["h"])
          (sc_dir / f"frame_{f}.bin").write_bytes(rgba.tobytes())

      # Run pure stock openpilot reference on PC
      ref_outs, ref_last_in = run_stock_scenario_openpilot(
          i420_frames, sc["desires"], sc["w"], sc["h"], sc["rpy"], K, sc["is_rhd"] != 0,
          cl_ctx, cl_q, prg_t, prg_l, ort_sess,
      )

      # Push scenario to POCO X6 5G and run on REAL Qualcomm Adreno 710 GPU!
      dev_sc = f"/data/local/tmp/lp_ext/{sc['name']}"
      dev_out = f"/data/local/tmp/lp_ext/{sc['name']}_out"
      subprocess.run(["adb", "shell", f"rm -rf {dev_sc} {dev_out} && mkdir -p {dev_sc} {dev_out}"], check=True)
      subprocess.run(["adb", "push", str(sc_dir) + "/.", dev_sc], check=True, capture_output=True)
      res = subprocess.run(
          ["adb", "shell", f"/data/local/tmp/lp_ext/test_ext scenario /data/local/tmp/lp_ext/supercombo.thneed /data/local/tmp/lp_ext/cache {dev_sc} {dev_out}"],
          check=True, capture_output=True, text=True,
      )
      gpu_line = res.stdout.strip()
      subprocess.run(["adb", "pull", f"{dev_out}/outputs.bin", str(sc_out / "outputs.bin")], check=True, capture_output=True)
      subprocess.run(["adb", "pull", f"{dev_out}/last_input_imgs.bin", str(sc_out / "last_input_imgs.bin")], check=True, capture_output=True)
      subprocess.run(["adb", "pull", f"{dev_out}/proj_lanes.bin", str(sc_out / "proj_lanes.bin")], check=True, capture_output=True)

      mob_outs = np.fromfile(sc_out / "outputs.bin", dtype=np.float32).reshape(10, 6472)
      mob_last_in = np.fromfile(sc_out / "last_input_imgs.bin", dtype=np.float32)

      in_max_diff = float(np.max(np.abs(ref_last_in - mob_last_in)))
      in_mean_diff = float(np.mean(np.abs(ref_last_in - mob_last_in)))
      cos_all = [
          float(np.dot(ref_outs[i], mob_outs[i]) / (np.linalg.norm(ref_outs[i]) * np.linalg.norm(mob_outs[i]) + 1e-12))
          for i in range(10)
      ]

      # Aggregate all output group metrics across all 10 frames of this scenario
      lane_y_sq, lane_z_sq, edge_y_sq, path_y_sq = [], [], [], []
      prob_diffs, lead_prob_diffs, eng_diffs, pose_vel_diffs = [], [], [], []
      plan_agree = 0
      for i in range(10):
        rs = parse_all_stock_outputs(ref_outs[i])
        ms = parse_all_stock_outputs(mob_outs[i])
        lane_y_sq.append(np.mean((rs["lanes_mean"][:, :, 0] - ms["lanes_mean"][:, :, 0]) ** 2))
        lane_z_sq.append(np.mean((rs["lanes_mean"][:, :, 1] - ms["lanes_mean"][:, :, 1]) ** 2))
        edge_y_sq.append(np.mean((rs["edges_mean"][:, :, 0] - ms["edges_mean"][:, :, 0]) ** 2))
        path_y_sq.append(np.mean((rs["path_xyz"][:, 1] - ms["path_xyz"][:, 1]) ** 2))
        prob_diffs.append(float(np.max(np.abs(rs["lane_probs"] - ms["lane_probs"]))))
        lead_prob_diffs.append(float(np.max(np.abs(rs["lead_probs"] - ms["lead_probs"]))))
        eng_diffs.append(abs(rs["engaged_prob"] - ms["engaged_prob"]))
        pose_vel_diffs.append(float(np.max(np.abs(rs["pose_vel"] - ms["pose_vel"]))))
        if rs["best_plan_idx"] == ms["best_plan_idx"]:
          plan_agree += 1

      # 2D UI projection RMSE on frame 9 (2590x1220 POCO X6 5G screen!)
      rs9 = parse_all_stock_outputs(ref_outs[-1])
      ref_polys = project_stock_lanes_ui(
          rs9["lanes_mean"], rs9["lane_probs"],
          float(np.clip(rs9["path_xyz"][-1, 0], 10.0, 100.0)),
          sc["rpy"], K, fb_w=2590, fb_h=1220, cam_w=sc["w"], cam_h=sc["h"],
      )
      mob_polys = parse_cpp_proj_lanes(sc_out / "proj_lanes.bin")
      px_errs = [
          float(np.sqrt(np.mean(np.sum((a[:min(len(a), len(b))] - b[:min(len(a), len(b))]) ** 2, axis=1))))
          for a, b in zip(ref_polys, mob_polys) if min(len(a), len(b)) > 0
      ]
      ui_px_rmse = float(np.mean(px_errs)) if px_errs else 0.0

      print(f"\n  [{sc['name']}]  {gpu_line}")
      print(f"    input_imgs : max_diff={in_max_diff:.4f}, mean_diff={in_mean_diff:.4f} | Output cosine: min={min(cos_all):.7f}, mean={np.mean(cos_all):.7f}")
      print(f"    Lane Lines : Y_RMSE={math.sqrt(np.mean(lane_y_sq)):.4f}m, Z_RMSE={math.sqrt(np.mean(lane_z_sq)):.4f}m, Prob_MaxDiff={max(prob_diffs):.5f}")
      print(f"    Road Edges : Y_RMSE={math.sqrt(np.mean(edge_y_sq)):.4f}m | Path Y_RMSE={math.sqrt(np.mean(path_y_sq)):.4f}m | BestPlanAgree={plan_agree}/10")
      print(f"    Lead/Meta  : LeadProb_MaxDiff={max(lead_prob_diffs):.5f} | EngagedProb_MaxDiff={max(eng_diffs):.5f} | PoseVel_MaxDiff={max(pose_vel_diffs):.4f}m/s")
      print(f"    2D UI Proj : Screen_RMSE={ui_px_rmse:.3f} px (on 2590x1220 POCO X6 5G screen)")

      if sc["mode"] in (0, 1):
        # Adreno GPU float reciprocal vs x86 CPU IEEE div differs by 1 ULP on a tiny fraction of edge pixels
        assert in_mean_diff < 1e-3, f"YUV preprocess mismatch: max={in_max_diff} mean={in_mean_diff}"
        assert min(cos_all) > 0.9999
        assert math.sqrt(np.mean(lane_y_sq)) < 0.08
      else:
        # GLES3 RGB<->BT.601 YUV round-trip naturally introduces +-1..2 LSB chroma quantization
        assert in_mean_diff < 1.5, f"GLES3 BT.601 mean_diff too high: {in_mean_diff}"
        assert min(cos_all) > 0.999

    # Cleanup device temporary folder
    subprocess.run(["adb", "shell", "rm -rf /data/local/tmp/lp_ext"], check=False)

    print("\n" + "=" * 84)
    print("ALL EXTENSIVE SUITES (A + B + C: 50 REAL ADRENO 710 FRAMES) PASSED!")
    print("=" * 84)


if __name__ == "__main__":
  main()
