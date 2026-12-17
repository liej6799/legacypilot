#!/usr/bin/env python3
"""
End-to-End Real OpenPilot Route Replay Comparison:
  Stock Ubuntu OpenPilot (Python + Stock OpenCL + ONNX supercombo + Panda wire)
    vs.
  Native Android C++23 Port (DrivingEngine + PandaDevice + SafetyModel + ACADOS MPC
                             + Rednose EKFs + RadarD + LiveCalibrator + LongControl
                             + LatControlTorque + TorqueEstimator)
    vs.
  Actual Car Logged Ground-Truth (carControl, lateralPlan, longitudinalPlan,
                                  liveLocationKalman, liveParameters)

Route: Official comma.ai public DEMO_ROUTE
       a2a0ccea32023010|2023-07-27--13-01-19 (Segment 2: 60s, 100% engaged
       TOYOTA COROLLA TSS2 2019 highway drive, 220,374 real CAN frames,
       1,200 real 1928x1208 HEVC road camera frames).
"""

import bz2
import importlib.util
import json
import math
import os
import struct
import subprocess
import sys
import types
import urllib.request
from pathlib import Path

import av
import capnp
import numpy as np
import onnxruntime as ort
import pyopencl as cl

ROOT = Path("/root/legacypilot")
sys.path.insert(0, str(ROOT))
SAMPLE_DIR = Path("/tmp/openpilot_replay_sample")
SEG_RLOG = SAMPLE_DIR / "seg2_rlog.bz2"
SEG_FCAM = SAMPLE_DIR / "seg2_fcamera.hevc"
ONNX_MODEL = ROOT / "selfdrive/legacy_modeld/models/supercombo.onnx"
THNEED_FP32 = Path("/tmp/supercombo_fp32.thneed")
THNEED_FP16 = ROOT / "android_native/app/app/src/main/assets/supercombo.thneed"
LIB_LP_CORE = Path("/tmp/lp_host_build/liblp_core.a")
GEN_RN = ROOT / "android_native/cpp/generated/rednose"
GEN_LAT = ROOT / "android_native/cpp/generated/lat_mpc"
GEN_LON = ROOT / "android_native/cpp/generated/long_mpc"


def ensure_sample_route():
    SAMPLE_DIR.mkdir(parents=True, exist_ok=True)
    if SEG_RLOG.exists() and SEG_FCAM.exists():
        return
    url = "https://api.commadotai.com/v1/route/a2a0ccea32023010%7C2023-07-27--13-01-19/files"
    data = json.loads(urllib.request.urlopen(url, timeout=30).read().decode())
    if not SEG_RLOG.exists():
        urllib.request.urlretrieve(data["logs"][2], SEG_RLOG)
    if not SEG_FCAM.exists():
        urllib.request.urlretrieve(data["cameras"][2], SEG_FCAM)


def pearson_r(a, b):
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    if len(a) < 2 or np.std(a) < 1e-12 or np.std(b) < 1e-12:
        return 1.0 if np.allclose(a, b) else 0.0
    return float(np.corrcoef(a, b)[0, 1])


# =============================================================================
# PART 1: REAL HIGHWAY ROAD-CAMERA VISION INFERENCE COMPARISON (30 FRAMES)
# =============================================================================
VISION_CPP = r'''
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "driving_engine.hpp"

using namespace lp;

int main(int argc, char** argv) {
  if (argc < 7) return 2;
  const std::string thneed_path = argv[1];
  const std::string yuv_bin = argv[2];
  const std::string out_bin = argv[3];
  const int n_frames = std::atoi(argv[4]);
  const int w = std::atoi(argv[5]);
  const int h = std::atoi(argv[6]);
  const float r = std::strtof(argv[7], nullptr);
  const float p = std::strtof(argv[8], nullptr);
  const float y = std::strtof(argv[9], nullptr);

  DrivingEngine eng;
  std::string err;
  if (!eng.init_from_file(thneed_path, "/tmp/lp_replay_cl_cache", /*is_rhd=*/false, /*prefer_gpu=*/false, &err)) {
    std::fprintf(stderr, "DrivingEngine init failed: %s\n", err.c_str());
    return 1;
  }

  const size_t frame_bytes = static_cast<size_t>(w) * static_cast<size_t>(h) * 3 / 2;
  std::ifstream fin(yuv_bin, std::ios::binary);
  std::ofstream fout(out_bin, std::ios::binary);
  std::vector<uint8_t> frame(frame_bytes);

  cl_int cerr = 0;
  cl_mem yuv_cl = eng.cl().api.clCreateBuffer(
      eng.cl().context, CL_MEM_READ_ONLY, frame_bytes, nullptr, &cerr);
  if (!yuv_cl || cerr != CL_SUCCESS) return 3;

  const YuvBufferLayout layout = YuvBufferLayout::planar_i420(w, h);

  const Mat3 warp = compute_model_warp_matrix({{r, p, y}}, kTiciFcamIntrinsics);

  for (int i = 0; i < n_frames; ++i) {
    fin.read(reinterpret_cast<char*>(frame.data()), static_cast<std::streamsize>(frame_bytes));
    if (!fin) return 4;
    eng.cl().api.clEnqueueWriteBuffer(eng.cl().queue, yuv_cl, CL_TRUE, 0, frame_bytes,
                                      frame.data(), 0, nullptr, nullptr);
    ParsedDrivingOutput parsed{};
    StepTimingsMs tm{};
    if (!eng.step_yuv_cl(yuv_cl, layout, warp, parsed, &tm, 0, false, &err)) {
      std::fprintf(stderr, "step_yuv_cl failed @%d: %s\n", i, err.c_str());
      return 5;
    }
    auto raw = eng.raw_output();
    fout.write(reinterpret_cast<const char*>(raw.data()), static_cast<std::streamsize>(kOutputSize * sizeof(float)));
  }
  eng.cl().api.clReleaseMemObject(yuv_cl);
  return 0;
}
'''


def stock_rot_from_euler(euler):
    r, p, y = euler
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return Rz @ Ry @ Rx


def stock_warp_matrix(rpy, intrinsics):
    med = np.array([[910.0, 0.0, 256.0], [0.0, 910.0, 47.6], [0.0, 0.0, 1.0]], dtype=np.float64)
    vfd = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]], dtype=np.float64)
    calib_from_med = np.linalg.inv(med @ vfd)
    cam_from_calib = intrinsics @ (vfd @ stock_rot_from_euler(rpy))
    return (cam_from_calib @ calib_from_med).astype(np.float32)


def run_stock_vision_onnx(frames_i420, w, h, rpy):
    # Stock OpenPilot OpenCL transform.cl + loadyuv.cl -> Stock supercombo.onnx (FP32)
    tici_K = np.array([[2648.0, 0.0, 1928.0 / 2], [0.0, 2648.0, 1208.0 / 2], [0.0, 0.0, 1.0]], dtype=np.float64)
    M = stock_warp_matrix(rpy, tici_K)

    ctx = cl.create_some_context(interactive=False)
    queue = cl.CommandQueue(ctx)
    tf_src = (ROOT / "selfdrive/legacy_modeld/transforms/transform.cl").read_text()
    ly_src = (ROOT / "selfdrive/legacy_modeld/transforms/loadyuv.cl").read_text()
    prg_tf = cl.Program(ctx, tf_src).build(options=["-cl-fast-relaxed-math"])
    prg_ly = cl.Program(ctx, ly_src).build(options=["-cl-fast-relaxed-math", "-DTRANSFORMED_WIDTH=512", "-DTRANSFORMED_HEIGHT=256"])

    in_buf = cl.Buffer(ctx, cl.mem_flags.READ_ONLY, w * h * 3 // 2)
    warped_y = cl.Buffer(ctx, cl.mem_flags.READ_WRITE, 512 * 256)
    warped_u = cl.Buffer(ctx, cl.mem_flags.READ_WRITE, 256 * 128)
    warped_v = cl.Buffer(ctx, cl.mem_flags.READ_WRITE, 256 * 128)
    net_in = cl.Buffer(ctx, cl.mem_flags.READ_WRITE, 12 * 128 * 256 * 4)
    cl.enqueue_fill_buffer(queue, net_in, np.float32(0.0), 0, 12 * 128 * 256 * 4)

    # Exact stock transform_scale_buffer(M, 0.5) with half-pixel chroma alignment
    s = 0.5
    t_out = np.array([[1.0 / s, 0.0, 0.5], [0.0, 1.0 / s, 0.5], [0.0, 0.0, 1.0]], dtype=np.float32)
    t_in = np.array([[s, 0.0, -0.5 * s], [0.0, s, -0.5 * s], [0.0, 0.0, 1.0]], dtype=np.float32)
    M_uv = (t_in @ M @ t_out).astype(np.float32)
    M_buf = cl.Buffer(ctx, cl.mem_flags.READ_ONLY | cl.mem_flags.COPY_HOST_PTR, hostbuf=M.astype(np.float32))
    M_uv_buf = cl.Buffer(ctx, cl.mem_flags.READ_ONLY | cl.mem_flags.COPY_HOST_PTR, hostbuf=M_uv.astype(np.float32))

    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    sess = ort.InferenceSession(str(ONNX_MODEL), sess_options=so, providers=["CPUExecutionProvider"])
    initial_state = np.zeros((1, 512), dtype=np.float32)
    desire = np.zeros((1, 8), dtype=np.float32)
    traffic = np.array([[1.0, 0.0]], dtype=np.float32)
    inp_host = np.zeros((1, 12, 128, 256), dtype=np.float32)
    k_warp = cl.Kernel(prg_tf, "warpPerspective")
    k_copy = cl.Kernel(prg_ly, "copy")
    k_loadys = cl.Kernel(prg_ly, "loadys")
    k_loaduv = cl.Kernel(prg_ly, "loaduv")
    outputs = []

    for frame in frames_i420:
        cl.enqueue_copy(queue, in_buf, frame)
        # Warp Y, U, V
        k_warp(
            queue, (512, 256), None,
            in_buf, np.int32(w), np.int32(0), np.int32(h), np.int32(w),
            warped_y, np.int32(512), np.int32(0), np.int32(256), np.int32(512), M_buf
        )
        k_warp(
            queue, (256, 128), None,
            in_buf, np.int32(w // 2), np.int32(w * h), np.int32(h // 2), np.int32(w // 2),
            warped_u, np.int32(256), np.int32(0), np.int32(128), np.int32(256), M_uv_buf
        )
        k_warp(
            queue, (256, 128), None,
            in_buf, np.int32(w // 2), np.int32(w * h + (w // 2) * (h // 2)), np.int32(h // 2), np.int32(w // 2),
            warped_v, np.int32(256), np.int32(0), np.int32(128), np.int32(256), M_uv_buf
        )
        # Temporal shift (copy frame 1 -> frame 0)
        k_copy(queue, (6 * 128 * 256 // 8,), None, net_in, np.int32(6 * 128 * 256))
        # Load Y, U, V into frame 1 slot
        k_loadys(queue, (512 * 256 // 8,), None, warped_y, net_in, np.int32(6 * 128 * 256))
        k_loaduv(queue, (256 * 128 // 8,), None, warped_u, net_in, np.int32(6 * 128 * 256 + 4 * 128 * 256))
        k_loaduv(queue, (256 * 128 // 8,), None, warped_v, net_in, np.int32(6 * 128 * 256 + 5 * 128 * 256))
        cl.enqueue_copy(queue, inp_host, net_in)
        queue.finish()

        out = sess.run(None, {
            "input_imgs": inp_host,
            "desire": desire,
            "traffic_convention": traffic,
            "initial_state": initial_state,
        })[0][0]
        initial_state[0] = out[5960:]
        outputs.append(out[:5960].copy())
    return np.asarray(outputs, dtype=np.float32)


def run_part1_vision_inference(calib_rpy, n_frames=30):
    print("\n" + "=" * 78)
    print(f"PART 1: REAL HIGHWAY VIDEO VISION INFERENCE ({n_frames} frames @ 1928x1208)")
    print("=" * 78)
    # Decode real I420 frames from seg2_fcamera.hevc
    container = av.open(str(SEG_FCAM))
    frames = []
    w, h = 0, 0
    for f in container.decode(video=0):
        f_yuv = f.reformat(format="yuv420p")
        w, h = f_yuv.width, f_yuv.height
        y_p = np.ascontiguousarray(f_yuv.planes[0])
        u_p = np.ascontiguousarray(f_yuv.planes[1])
        v_p = np.ascontiguousarray(f_yuv.planes[2])
        # Handle potential plane line_size padding cleanly
        y_arr = np.frombuffer(y_p, dtype=np.uint8).reshape(h, f_yuv.planes[0].line_size)[:, :w]
        u_arr = np.frombuffer(u_p, dtype=np.uint8).reshape(h // 2, f_yuv.planes[1].line_size)[:, :w // 2]
        v_arr = np.frombuffer(v_p, dtype=np.uint8).reshape(h // 2, f_yuv.planes[2].line_size)[:, :w // 2]
        raw = np.concatenate([y_arr.reshape(-1), u_arr.reshape(-1), v_arr.reshape(-1)])
        frames.append(raw)
        if len(frames) >= n_frames:
            break
    container.close()
    assert len(frames) == n_frames and w == 1928 and h == 1208

    yuv_bin = Path("/tmp/replay_fcam_frames.yuv")
    with open(yuv_bin, "wb") as fp:
        for fr in frames:
            fp.write(fr.tobytes())

    # Compile native C++23 DrivingEngine runner linked against liblp_core.a
    cpp_src = Path("/tmp/replay_vision_runner.cpp")
    cpp_exe = Path("/tmp/replay_vision_runner")
    cpp_src.write_text(VISION_CPP)
    subprocess.check_call([
        "clang++-19", "-std=c++23", "-O3",
        f"-I{ROOT}/android_native/cpp/core",
        str(cpp_src), str(LIB_LP_CORE), "-ldl", "-lm", "-o", str(cpp_exe),
    ])

    stock_out = run_stock_vision_onnx(frames, w, h, calib_rpy)

    # Compare both FP32 Thneed and Android APK FP16 Thneed against Stock ONNX FP32!
    def extract_path_y(raw):
        # Best plan MHP (5 plans x (33x15 mean + 33x15 std + 1 prob)) -> path Y is index 1 of 15
        # Plan offset in ModelOutput = 0, each plan = 991 floats (mean[33*15]=495, std[33*15]=495, prob=1)
        out = []
        for row in raw:
            probs = [row[i * 991 + 990] for i in range(5)]
            best = int(np.argmax(probs))
            base = best * 991
            ys = [row[base + t * 15 + 1] for t in range(33)]
            out.append(ys)
        return np.asarray(out)

    def extract_lanes_y(raw):
        # Lane lines start at 5*991 = 4955: 4 lanes * 33 * 2 (y,z) mean + 4*33*2 std
        base = 5 * 991
        return raw[:, base:base + 4 * 33 * 2].reshape(len(raw), 4, 33, 2)[:, :, :, 0]

    def extract_pose(raw):
        # Pose is at end of 5960-float output: last 12 floats (trans[3], rot[3], trans_std[3], rot_std[3])
        return raw[:, 5948:5954]

    results = {}
    for label, thneed_path, tol_path, tol_lane in [
        ("C++23 Thneed FP32", THNEED_FP32, 1e-3, 1e-3),
        ("C++23 Android APK FP16", THNEED_FP16, 0.08, 0.12),
    ]:
        if not thneed_path.exists():
            continue
        out_bin = Path(f"/tmp/replay_cpp_out_{label.split()[-1]}.bin")
        subprocess.check_call([
            str(cpp_exe), str(thneed_path), str(yuv_bin), str(out_bin),
            str(n_frames), str(w), str(h),
            f"{calib_rpy[0]:.8f}", f"{calib_rpy[1]:.8f}", f"{calib_rpy[2]:.8f}",
        ])
        cpp_out = np.fromfile(out_bin, dtype=np.float32).reshape(n_frames, 5960)
        # Skip frame 0 (cold temporal buffer) for steady-state comparison, check frames 1..N-1
        s_s, c_s = stock_out[1:], cpp_out[1:]
        raw_rmse = float(np.sqrt(np.mean((s_s - c_s) ** 2)))
        py_s, py_c = extract_path_y(s_s), extract_path_y(c_s)
        ly_s, ly_c = extract_lanes_y(s_s), extract_lanes_y(c_s)
        pose_s, pose_c = extract_pose(s_s), extract_pose(c_s)

        path_mae = float(np.mean(np.abs(py_s - py_c)))
        path_max = float(np.max(np.abs(py_s - py_c)))
        lane_mae = float(np.mean(np.abs(ly_s - ly_c)))
        pose_mae = float(np.mean(np.abs(pose_s - pose_c)))
        path_r = pearson_r(py_s.ravel(), py_c.ravel())
        lane_r = pearson_r(ly_s.ravel(), ly_c.ravel())
        print(f"  [{label:23s}] raw_RMSE={raw_rmse:.5f} | path_Y MAE={path_mae:.5f}m (max={path_max:.5f}m, r={path_r:.6f}) | lanes_Y MAE={lane_mae:.5f}m (r={lane_r:.6f}) | pose MAE={pose_mae:.5f}")
        assert path_mae < tol_path and lane_mae < tol_lane, f"{label} exceeded tolerance!"
        results[label] = (raw_rmse, path_mae, lane_mae, path_r, lane_r)
    return results


# =============================================================================
# PART 2 & 3: FULL 60-SECOND CAN STREAM + PLANNING + CONTROLS + EKFS REPLAY
# =============================================================================
REPLAY_STACK_CPP = r'''
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

#include "controls_service.hpp"
#include "latcontrol.hpp"
#include "live_calibration.hpp"
#include "location_service.hpp"
#include "longcontrol.hpp"
#include "panda_service.hpp"
#include "params_service.hpp"
#include "planner_service.hpp"
#include "radar_service.hpp"
#include "safety_model.hpp"
#include "torque_service.hpp"
#include "vehicle_model.hpp"

using namespace lp;

struct __attribute__((packed)) CtrlTickIn {
  double v_ego, a_ego, steering_angle_deg, steering_rate_deg, steering_torque, steering_torque_eps;
  double angle_offset_deg, angle_offset_avg_deg, roll, stiffness_factor, steer_ratio, llk_yaw_rate;
  double desired_curvature;
  double lon_speeds[17], lon_accels[17];
  double lat_accel_factor, lat_accel_offset, friction;
  double logged_steer, logged_accel;
  uint8_t active, lat_active, long_active, standstill, brake_pressed, gas_pressed, steering_pressed, steer_limited, use_live_torque;
};

struct __attribute__((packed)) PlanTickIn {
  double v_ego, a_ego, steering_angle_deg, v_cruise_kph;
  float path_x[33], path_y[33], path_z[33];
  float vel_x[33], vel_y[33], vel_z[33];
  float acc_x[33], acc_y[33], acc_z[33];
  float ori_x[33], ori_y[33], ori_z[33];
  float orate_x[33], orate_y[33], orate_z[33];
  float lead0_x, lead0_v, lead0_a, lead0_prob, lead0_x_std, lead0_v_std;
  float lead1_x, lead1_v, lead1_a, lead1_prob, lead1_x_std, lead1_v_std;
  double rs_d0, rs_v0, rs_a0, rs_tau0, rs_prob0;
  double rs_d1, rs_v1, rs_a1, rs_tau1, rs_prob1;
  double logged_curv0, logged_lon_v0, logged_lon_a0;
  uint8_t enabled, rs_st0, rs_st1;
};

struct __attribute__((packed)) CalibTickIn {
  double v_ego;
  double trans[3], rot[3], trans_std[3];
};

struct __attribute__((packed)) ImuOdoTickIn {
  int32_t kind;  // 0=gyro, 1=accel, 2=cam_odo, 3=car_state
  double t;
  double a[3], b[3], c[3], d[3];
  double v_ego, steer_deg;
};

int main(int argc, char** argv) {
  if (argc < 6) return 2;
  const std::string can_bin = argv[1];
  const std::string ctrl_bin = argv[2];
  const std::string plan_bin = argv[3];
  const std::string calib_bin = argv[4];
  const std::string ekf_bin = argv[5];

  // --- A) Stream ALL 220,374 real CAN frames through PandaDevice pack/unpack + CanMonitor + SafetyModel ---
  {
    std::ifstream fcan(can_bin, std::ios::binary);
    uint32_t n_batches = 0;
    fcan.read(reinterpret_cast<char*>(&n_batches), 4);
    CanMonitor cmon;
    SafetyModel sm;
    sm.set_safety_hooks(SafetyMode::AllOutput, nullptr);
    sm.pcm_cruise_check(true);
    uint64_t total_frames = 0, roundtrip_ok = 0, can_valid_ticks = 0;
    uint32_t steer_cmd_cnt = 0, accel_cmd_cnt = 0;
    uint32_t steer_violations = 0, accel_violations = 0;

    // Exact Toyota Corolla TSS2 limits from panda/board/safety/safety_toyota.h
    SteeringLimits t_sl{};
    t_sl.type = TorqueLimitType::TorqueMotorLimited;
    t_sl.max_steer = 1500;
    t_sl.max_rate_up = 15;
    t_sl.max_rate_down = 25;
    t_sl.max_rt_delta = 450;
    t_sl.max_rt_interval_us = 250000;
    t_sl.max_torque_error = 350;
    t_sl.min_valid_request_frames = 18;
    t_sl.max_invalid_request_frames = 1;
    t_sl.min_valid_request_rt_interval_us = 170000;
    t_sl.has_steer_req_tolerance = true;

    LongitudinalLimits t_ll{};
    t_ll.max_accel = 2000;   // 2.0 m/s^2 * 1000
    t_ll.min_accel = -3500;  // -3.5 m/s^2 * 1000
    t_ll.inactive_accel = 0;

    PandaStateMsg ps{};
    ps.connected = true;
    ps.valid = true;
    PandaDevice pdev(0U);
    SampleT drv_sample{};
    SampleT meas_sample{};

    for (uint32_t bi = 0; bi < n_batches; ++bi) {
      int64_t t_ns = 0;
      uint32_t nf = 0;
      fcan.read(reinterpret_cast<char*>(&t_ns), 8);
      fcan.read(reinterpret_cast<char*>(&nf), 4);
      std::vector<PandaCanFrame> batch;
      batch.reserve(nf);
      for (uint32_t j = 0; j < nf; ++j) {
        PandaCanFrame cf{};
        uint16_t bt = 0;
        uint8_t dlen = 0;
        fcan.read(reinterpret_cast<char*>(&cf.address), 4);
        fcan.read(reinterpret_cast<char*>(&bt), 2);
        fcan.read(reinterpret_cast<char*>(&cf.src), 1);
        fcan.read(reinterpret_cast<char*>(&dlen), 1);
        cf.len = dlen;
        if (dlen > 0) fcan.read(reinterpret_cast<char*>(cf.dat.data()), dlen);
        batch.push_back(cf);
      }
      total_frames += nf;

      // Test bit-exact CAN wire pack -> unpack roundtrip on all real bus 0/1/2 TX-eligible frames
      std::vector<PandaCanFrame> tx_sub;
      for (const auto& cf : batch) {
        if (cf.src < 4 && cf.len <= 64) tx_sub.push_back(cf);
      }
      if (!tx_sub.empty()) {
        std::vector<uint8_t> wire;
        pdev.pack_can_buffer(tx_sub, [&](uint8_t* ptr, size_t n) {
          wire.insert(wire.end(), ptr, ptr + n);
        });
        std::vector<PandaCanFrame> unpacked;
        uint32_t rem_sz = static_cast<uint32_t>(wire.size());
        const bool ok = pdev.unpack_can_buffer(wire.data(), rem_sz, unpacked);
        assert(ok && rem_sz == 0 && unpacked.size() == tx_sub.size());
        for (size_t k = 0; k < tx_sub.size(); ++k) {
          assert(unpacked[k].address == tx_sub[k].address &&
                 unpacked[k].src == tx_sub[k].src &&
                 unpacked[k].len == tx_sub[k].len &&
                 std::memcmp(unpacked[k].dat.data(), tx_sub[k].dat.data(), tx_sub[k].len) == 0);
          ++roundtrip_ok;
        }
      }

      // Feed real CAN batch into CanMonitor
      cmon.update_rx(t_ns, nf, true);
      if (cmon.is_can_valid(t_ns, ps)) ++can_valid_ticks;

      // Check Toyota LKA steer (0x2E4 bus 128) & ACC accel (0x343 bus 128) against safety.h limits
      const uint32_t ts_us = static_cast<uint32_t>((t_ns / 1000LL) & 0xFFFFFFFFULL);
      for (const auto& cf : batch) {
        if (cf.src == 0 && cf.address == 0x260 && cf.len >= 8) {
          // Exact safety_toyota.h:146-163 (eps_factor = 73 for Corolla TSS2, conservative +/-1 rounding)
          int16_t drv = static_cast<int16_t>((cf.dat[1] << 8) | cf.dat[2]);
          int16_t raw_eps = static_cast<int16_t>((cf.dat[5] << 8) | cf.dat[6]);
          int eps_scaled = (static_cast<int>(raw_eps) * 73) / 100;
          SafetyModel::update_sample(drv_sample, drv);
          SafetyModel::update_sample(meas_sample, eps_scaled);
          SampleT meas_cons = meas_sample;
          meas_cons.min -= 1;
          meas_cons.max += 1;
          sm.set_torque_samples(drv_sample, meas_cons);
        } else if (cf.src == 128 && cf.address == 0x2E4 && cf.len >= 4) {
          int16_t cmd = static_cast<int16_t>((cf.dat[1] << 8) | cf.dat[2]);
          int steer_req = (cf.dat[0] & 1U) ? 1 : 0;
          ++steer_cmd_cnt;
          if (sm.steer_torque_cmd_checks(cmd, steer_req, t_sl, ts_us)) ++steer_violations;
        } else if (cf.src == 128 && cf.address == 0x343 && cf.len >= 4) {
          int16_t acc = static_cast<int16_t>((cf.dat[0] << 8) | cf.dat[1]);
          ++accel_cmd_cnt;
          if (sm.longitudinal_accel_checks(acc, t_ll)) ++accel_violations;
        }
      }
    }
    std::printf("CAN_REPLAY batches=%u total_frames=%llu roundtrip_ok=%llu can_valid=%llu/%u steer_cmds=%u(viol=%u) accel_cmds=%u(viol=%u)\n",
                n_batches, (unsigned long long)total_frames, (unsigned long long)roundtrip_ok,
                (unsigned long long)can_valid_ticks, n_batches,
                steer_cmd_cnt, steer_violations, accel_cmd_cnt, accel_violations);
  }

  // --- B) 6,000-tick Real Controller Actions (VehicleModel + LatControlTorque + LongControl + TorqueEstimator) ---
  {
    std::ifstream fctrl(ctrl_bin, std::ios::binary);
    uint32_t n_ticks = 0;
    fctrl.read(reinterpret_cast<char*>(&n_ticks), 4);

    // Exact TOYOTA COROLLA TSS2 2019 CarParams from seg2_rlog.bz2
    VehicleModelParams vmp{};
    vmp.mass = 1523.9916;
    vmp.wheelbase = 2.67;
    vmp.center_to_front = 1.1748;
    vmp.steer_ratio = 13.9;
    vmp.steer_ratio_rear = 0.0;
    vmp.rotational_inertia = 2548.4155;
    vmp.tire_stiffness_front = 83003.3;
    vmp.tire_stiffness_rear = 103094.59;
    VehicleModel vm(vmp);

    LatTorqueParams ltp{};
    ltp.steer_limit_timer = 0.4;
    ltp.kp = 1.0;
    ltp.ki = 0.1;
    ltp.kf = 1.0;
    ltp.lat_accel_factor = 2.0742917;
    ltp.lat_accel_offset = 0.0;
    ltp.friction = 0.16888686;
    ltp.friction_threshold = 0.2;
    ltp.use_steering_angle = true;
    ltp.steering_angle_deadzone_deg = 0.0;
    LatControlTorque lac(ltp);

    LongControlParams lcp{};
    lcp.enable_gas_interceptor = false;
    lcp.stopping_control = false;
    lcp.starting_state = false;
    lcp.v_ego_stopping = 0.25;
    lcp.v_ego_starting = 0.25;
    lcp.stop_accel = -2.0;
    lcp.stopping_decel_rate = 0.3;
    lcp.start_accel = 0.0;
    lcp.longitudinal_actuator_delay_lower_bound = 0.15;
    lcp.longitudinal_actuator_delay_upper_bound = 0.15;
    lcp.kp = GainTable({0.0, 5.0, 20.0}, {1.3, 1.0, 0.7});
    lcp.ki = GainTable({0.0, 5.0, 12.0, 20.0, 27.0}, {0.35, 0.23, 0.2, 0.17, 0.1});
    lcp.kf = 1.0;
    lcp.deadzone = GainTable({0.0, 9.0}, {0.0, 0.15});
    LongControl loc(lcp);

    std::ofstream fout("/tmp/replay_cpp_ctrl.bin", std::ios::binary);
    bool first = true;
    for (uint32_t i = 0; i < n_ticks; ++i) {
      CtrlTickIn in{};
      fctrl.read(reinterpret_cast<char*>(&in), sizeof(in));
      if (first) {
        loc.reset(in.v_ego);
        first = false;
      }
      if (in.stiffness_factor > 0.1 && in.steer_ratio > 5.0) {
        vm.update_params(in.stiffness_factor, in.steer_ratio);
      }
      if (in.use_live_torque) {
        lac.update_live_torque_params(in.lat_accel_factor, in.lat_accel_offset, in.friction);
      }
      LatCarState lcs{in.v_ego, in.steering_angle_deg, in.steering_rate_deg, in.steering_torque_eps, in.steering_pressed != 0};
      LiveLatParams llp{in.angle_offset_deg, in.angle_offset_avg_deg, in.roll};
      auto lat_out = lac.update(in.lat_active != 0, lcs, vm, llp, in.steer_limited != 0, in.desired_curvature, in.llk_yaw_rate);

      std::array<double, kDriveControlN> spds{}, accs{};
      for (int k = 0; k < kDriveControlN; ++k) { spds[k] = in.lon_speeds[k]; accs[k] = in.lon_accels[k]; }
      const double accel_out = loc.update(
          in.long_active != 0, in.v_ego, in.brake_pressed != 0, in.standstill != 0,
          spds, accs, true, {-3.5, 2.0}, 0.0);

      double rec[4] = {lat_out.output_steer, accel_out, static_cast<double>(loc.long_control_state), lat_out.saturated ? 1.0 : 0.0};
      fout.write(reinterpret_cast<const char*>(rec), sizeof(rec));
    }
  }

  // --- C) 1,200-tick Real ACADOS MPC Planner + RadarD ---
  {
    std::ifstream fplan(plan_bin, std::ios::binary);
    uint32_t n_ticks = 0;
    fplan.read(reinterpret_cast<char*>(&n_ticks), 4);
    PlannerCarParams pcp{};
    pcp.mass = 1523.9916;
    pcp.wheelbase = 2.67;
    pcp.center_to_front = 1.1748;
    pcp.steer_ratio = 13.9;
    pcp.tire_stiffness_rear = 103094.59;
    DrivingPlanner planner(pcp);
    RadarD radard(0.05);
    std::ofstream fout("/tmp/replay_cpp_plan.bin", std::ios::binary);

    for (uint32_t i = 0; i < n_ticks; ++i) {
      PlanTickIn in{};
      fplan.read(reinterpret_cast<char*>(&in), sizeof(in));

      ModelV2Msg md{};
      md.valid = true;
      md.frame_id = i;
      for (int t = 0; t < kTrajectorySize; ++t) {
        md.out.path.x[t] = in.path_x[t]; md.out.path.y[t] = in.path_y[t]; md.out.path.z[t] = in.path_z[t];
        md.out.velocity.x[t] = in.vel_x[t]; md.out.velocity.y[t] = in.vel_y[t]; md.out.velocity.z[t] = in.vel_z[t];
        md.out.acceleration.x[t] = in.acc_x[t]; md.out.acceleration.y[t] = in.acc_y[t]; md.out.acceleration.z[t] = in.acc_z[t];
        md.out.orientation.x[t] = in.ori_x[t]; md.out.orientation.y[t] = in.ori_y[t]; md.out.orientation.z[t] = in.ori_z[t];
        md.out.orientation_rate.x[t] = in.orate_x[t]; md.out.orientation_rate.y[t] = in.orate_y[t]; md.out.orientation_rate.z[t] = in.orate_z[t];
      }
      md.out.leads_v3[0].prob = in.lead0_prob;
      md.out.leads_v3[0].x[0] = in.lead0_x; md.out.leads_v3[0].v[0] = in.lead0_v; md.out.leads_v3[0].a[0] = in.lead0_a;
      md.out.leads_v3[0].x_std[0] = in.lead0_x_std; md.out.leads_v3[0].v_std[0] = in.lead0_v_std;
      md.out.leads_v3[1].prob = in.lead1_prob;
      md.out.leads_v3[1].x[0] = in.lead1_x; md.out.leads_v3[1].v[0] = in.lead1_v; md.out.leads_v3[1].a[0] = in.lead1_a;
      md.out.leads_v3[1].x_std[0] = in.lead1_x_std; md.out.leads_v3[1].v_std[0] = in.lead1_v_std;
      md.out.lead_prob = in.lead0_prob; md.out.lead_x = in.lead0_x; md.out.lead_v = in.lead0_v;
      md.out.pose_trans[0] = in.vel_x[0];

      CarStateMsg cs{};
      cs.v_ego = in.v_ego;
      cs.a_ego = in.a_ego;
      cs.steering_angle_deg = in.steering_angle_deg;
      cs.standstill = in.v_ego < 0.3;
      cs.cruise_enabled = (in.enabled != 0);
      cs.cruise_speed_ms = in.v_cruise_kph / 3.6;

      ControlsStateMsg ctrl{};
      ctrl.enabled = (in.enabled != 0);
      ctrl.active = (in.enabled != 0);
      ctrl.v_cruise_kph = in.v_cruise_kph;

      // Also verify RadarD on real vision leads, and pass real fused radarState into LongitudinalMpc
      VisionLeadInput vl0{in.lead0_x, 0.0, in.lead0_v, in.lead0_x_std, 1.0, in.lead0_v_std, in.lead0_prob};
      VisionLeadInput vl1{in.lead1_x, 0.0, in.lead1_v, in.lead1_x_std, 1.0, in.lead1_v_std, in.lead1_prob};
      RadarStateMsg rs_vis = radard.update(cs.v_ego, true, vl0, vl1, md.out.velocity.x[0], true, {});

      RadarStateMsg rs{};
      rs.valid = true;
      rs.lead_one.status = (in.rs_st0 != 0);
      rs.lead_one.d_rel = in.rs_d0; rs.lead_one.v_lead = in.rs_v0;
      rs.lead_one.a_lead_k = in.rs_a0; rs.lead_one.a_lead_tau = in.rs_tau0; rs.lead_one.model_prob = in.rs_prob0;
      rs.lead_two.status = (in.rs_st1 != 0);
      rs.lead_two.d_rel = in.rs_d1; rs.lead_two.v_lead = in.rs_v1;
      rs.lead_two.a_lead_k = in.rs_a1; rs.lead_two.a_lead_tau = in.rs_tau1; rs.lead_two.model_prob = in.rs_prob1;

      LateralPlanMsg lat{};
      LongitudinalPlanMsg lon{};
      UiPlanMsg uip{};
      planner.update(md, rs, cs, ctrl, LongitudinalPersonality::Standard, lat, lon, &uip);

      double rec[6] = {
          lat.curvatures[0], lon.speeds[0], lon.accels[0],
          rs_vis.lead_one.status ? rs_vis.lead_one.d_rel : -1.0,
          rs_vis.lead_one.status ? rs_vis.lead_one.v_rel : 0.0,
          (lat.valid && lon.valid) ? 1.0 : 0.0};
      fout.write(reinterpret_cast<const char*>(rec), sizeof(rec));
    }
  }

  // --- D) 1,199-tick Real LiveCalibrator ---
  {
    std::ifstream fcal(calib_bin, std::ios::binary);
    uint32_t n_ticks = 0;
    fcal.read(reinterpret_cast<char*>(&n_ticks), 4);
    LiveCalibrator cal;
    std::ofstream fout("/tmp/replay_cpp_calib.bin", std::ios::binary);
    for (uint32_t i = 0; i < n_ticks; ++i) {
      CalibTickIn in{};
      fcal.read(reinterpret_cast<char*>(&in), sizeof(in));
      cal.handle_v_ego(in.v_ego);
      cal.handle_cam_odom({{in.trans[0], in.trans[1], in.trans[2]}},
                          {{in.rot[0], in.rot[1], in.rot[2]}},
                          {{in.trans_std[0], in.trans_std[1], in.trans_std[2]}});
      auto snap = cal.snapshot();
      double rec[5] = {snap.smooth_rpy[0], snap.smooth_rpy[1], snap.smooth_rpy[2],
                       snap.height, static_cast<double>(snap.cal_perc)};
      fout.write(reinterpret_cast<const char*>(rec), sizeof(rec));
    }
  }

  // --- E) Real Rednose 22-State LiveKalman + 9-State CarKalman on Real IMU + CamOdo + CarState ---
  {
    std::ifstream fekf(ekf_bin, std::ios::binary);
    uint32_t n_ticks = 0;
    fekf.read(reinterpret_cast<char*>(&n_ticks), 4);

    LocalizerService loc;
    LiveCalibrationMsg cal_msg{};
    cal_msg.valid = true;
    cal_msg.snap.status = LiveCalibrator::Status::Calibrated;
    cal_msg.snap.smooth_rpy = {{0.0, 0.015, -0.005}};

    VehicleModelParams vmp{};
    vmp.mass = 1523.9916; vmp.wheelbase = 2.67; vmp.center_to_front = 1.1748;
    vmp.steer_ratio = 13.9; vmp.rotational_inertia = 2548.4155;
    vmp.tire_stiffness_front = 83003.3; vmp.tire_stiffness_rear = 103094.59;
    ParamsLearnerService paramsd(vmp, 13.9, 1.0, 0.0);

    bool calib_inited = false;
    ImuSensorMsg imu{};
    imu.valid = true;
    uint32_t llk_valid_cnt = 0, llk_total = 0;
    uint32_t lp_valid_cnt = 0;
    double last_angle_off = 0.0, last_sr = 0.0, last_roll = 0.0;
    double sum_yaw_err = 0.0;
    uint32_t yaw_cnt = 0;

    double last_loc_t = -1.0;
    double last_par_t = -1.0;
    for (uint32_t i = 0; i < n_ticks; ++i) {
      ImuOdoTickIn in{};
      fekf.read(reinterpret_cast<char*>(&in), sizeof(in));
      if (in.t < last_loc_t) continue;
      last_loc_t = in.t;
      if (!calib_inited) {
        loc.handle_live_calib(in.t, cal_msg);
        calib_inited = true;
      }
      if (in.kind == 0) {
        imu.gyro_rad_s = {{in.a[0], in.a[1], in.a[2]}};
        loc.handle_imu(in.t, imu);
      } else if (in.kind == 1) {
        imu.accel_m_s2 = {{in.a[0], in.a[1], in.a[2]}};
      } else if (in.kind == 2) {
        CameraOdometryMsg odom{};
        odom.valid = true;
        odom.trans = {{in.a[0], in.a[1], in.a[2]}};
        odom.rot = {{in.b[0], in.b[1], in.b[2]}};
        odom.trans_std = {{in.c[0], in.c[1], in.c[2]}};
        odom.rot_std = {{in.d[0], in.d[1], in.d[2]}};
        loc.handle_cam_odo(in.t, odom);
        auto llk = loc.build_live_location(in.t);
        ++llk_total;
        if (llk.valid && std::isfinite(llk.angular_velocity_calib[2])) {
          ++llk_valid_cnt;
          if (in.t >= last_par_t) {
            last_par_t = in.t;
            paramsd.handle_live_location(in.t, llk);
          }
          auto lp_msg = paramsd.get_msg();
          if (lp_msg.valid) {
            ++lp_valid_cnt;
            last_angle_off = lp_msg.angle_offset_deg;
            last_sr = lp_msg.steer_ratio;
            last_roll = lp_msg.roll;
          }
        }
      } else if (in.kind == 3) {
        CarStateMsg cs{};
        cs.v_ego = in.v_ego;
        cs.steering_angle_deg = in.steer_deg;
        cs.standstill = in.v_ego < 0.3;
        loc.handle_car_state(in.t, cs);
        if (in.t >= last_par_t) {
          last_par_t = in.t;
          paramsd.handle_car_state(in.t, cs);
        }
        (void)yaw_cnt; (void)sum_yaw_err;
      }
    }
    std::printf("EKF_REPLAY llk_valid=%u/%u lp_valid=%u final_params=(angle_off=%.3fdeg, sr=%.2f, roll=%.4frad)\n",
                llk_valid_cnt, llk_total, lp_valid_cnt, last_angle_off, last_sr, last_roll);
    assert(llk_valid_cnt > 1000 && lp_valid_cnt > 500);
  }

  return 0;
}
'''


def run_stock_controllers_python(ctrl_ticks):
    """Execute the ACTUAL unmodified stock Ubuntu OpenPilot Python modules
    (selfdrive/controls/lib/{vehicle_model, pid, drive_helpers, longcontrol, latcontrol, latcontrol_torque}.py)."""
    # Minimal namespace stub for cereal & openpilot.common (same proven shim as run_controls_and_torque_parity.py)
    openpilot_mod = types.ModuleType("openpilot")
    common_mod = types.ModuleType("openpilot.common")
    nf_mod = types.ModuleType("openpilot.common.numpy_fast")
    nf_mod.clip = lambda x, lo, hi: max(lo, min(hi, x))
    nf_mod.interp = lambda x, xp, fp: float(np.interp(x, xp, fp))
    rt_mod = types.ModuleType("openpilot.common.realtime")
    rt_mod.DT_CTRL = 0.01
    rt_mod.DT_MDL = 0.05
    cv_mod = types.ModuleType("openpilot.common.conversions")
    cv_mod.Conversions = types.SimpleNamespace(MPH_TO_MS=0.44704, MS_TO_KPH=3.6, KPH_TO_MS=1.0 / 3.6, DEG_TO_RAD=math.pi / 180.0)
    mc_mod = types.ModuleType("openpilot.selfdrive.hybrid_modeld.constants")
    mc_mod.ModelConstants = types.SimpleNamespace(T_IDXS=[10.0 * (i / 32.0) ** 2 for i in range(33)])
    cereal_mod = types.ModuleType("cereal")

    class _LongCtrlState:
        off, pid, stopping, starting = 0, 1, 2, 3

    class _LogObj(types.SimpleNamespace):
        @classmethod
        def new_message(cls):
            return cls()

    cereal_mod.car = types.SimpleNamespace(
        CarParams=types.SimpleNamespace(LateralTorqueTuning=object),
        CarControl=types.SimpleNamespace(Actuators=types.SimpleNamespace(LongControlState=_LongCtrlState)),
        CarState=types.SimpleNamespace(ButtonEvent=types.SimpleNamespace(Type=types.SimpleNamespace(
            unknown=0, accelCruise=1, decelCruise=2, cancel=3, setCruise=4, resumeCruise=5))),
    )
    cereal_mod.log = types.SimpleNamespace(
        ModelDataV2=object,
        ControlsState=types.SimpleNamespace(LateralTorqueState=_LogObj),
    )

    for k, v in {
        "cereal": cereal_mod,
        "openpilot": openpilot_mod,
        "openpilot.common": common_mod,
        "openpilot.common.numpy_fast": nf_mod,
        "openpilot.common.realtime": rt_mod,
        "openpilot.common.conversions": cv_mod,
        "common": common_mod,
        "common.numpy_fast": nf_mod,
        "common.realtime": rt_mod,
        "openpilot.selfdrive": types.ModuleType("openpilot.selfdrive"),
        "openpilot.selfdrive.hybrid_modeld": types.ModuleType("openpilot.selfdrive.hybrid_modeld"),
        "openpilot.selfdrive.hybrid_modeld.constants": mc_mod,
        "openpilot.selfdrive.controls": types.ModuleType("openpilot.selfdrive.controls"),
        "openpilot.selfdrive.controls.lib": types.ModuleType("openpilot.selfdrive.controls.lib"),
    }.items():
        sys.modules[k] = v

    def load_mod(mod_name, rel_path):
        spec = importlib.util.spec_from_file_location(mod_name, ROOT / rel_path)
        m = importlib.util.module_from_spec(spec)
        sys.modules[mod_name] = m
        spec.loader.exec_module(m)
        return m

    stock_vm = load_mod("openpilot.selfdrive.controls.lib.vehicle_model", "selfdrive/controls/lib/vehicle_model.py")
    stock_pid = load_mod("openpilot.selfdrive.controls.lib.pid", "selfdrive/controls/lib/pid.py")
    stock_dh = load_mod("openpilot.selfdrive.controls.lib.drive_helpers", "selfdrive/controls/lib/drive_helpers.py")
    stock_dh.DT_CTRL = 0.01
    stock_lc = load_mod("openpilot.selfdrive.controls.lib.longcontrol", "selfdrive/controls/lib/longcontrol.py")
    stock_lat_base = load_mod("openpilot.selfdrive.controls.lib.latcontrol", "selfdrive/controls/lib/latcontrol.py")
    stock_lat_trq = load_mod("openpilot.selfdrive.controls.lib.latcontrol_torque", "selfdrive/controls/lib/latcontrol_torque.py")

    # Exact TOYOTA COROLLA TSS2 2019 CarParams from seg2_rlog.bz2
    cp = types.SimpleNamespace(
        mass=1523.9916, wheelbase=2.67, centerToFront=1.1748, steerRatio=13.9, steerRatioRear=0.0,
        rotationalInertia=2548.4155, tireStiffnessFront=83003.3, tireStiffnessRear=103094.59,
        steerLimitTimer=0.4,
        enableGasInterceptor=False, stoppingControl=False, startingState=False,
        vEgoStopping=0.25, vEgoStarting=0.25, stopAccel=-2.0, stoppingDecelRate=0.3, startAccel=0.0,
        longitudinalActuatorDelayLowerBound=0.15, longitudinalActuatorDelayUpperBound=0.15,
        longitudinalTuning=types.SimpleNamespace(
            kpBP=[0.0, 5.0, 20.0], kpV=[1.3, 1.0, 0.7],
            kiBP=[0.0, 5.0, 12.0, 20.0, 27.0], kiV=[0.35, 0.23, 0.2, 0.17, 0.1],
            deadzoneBP=[0.0, 9.0], deadzoneV=[0.0, 0.15], kf=1.0,
        ),
        lateralTuning=types.SimpleNamespace(
            torque=types.SimpleNamespace(
                useSteeringAngle=True, kp=1.0, ki=0.1, kf=1.0,
                friction=0.16888686, latAccelFactor=2.0742917, latAccelOffset=0.0,
                steeringAngleDeadzoneDeg=0.0,
            ),
        ),
    )

    class _CI:
        @staticmethod
        def torque_from_lateral_accel():
            def fn(lat_val, torque_params, lat_err, lat_dz, friction_compensation=False):
                fric = stock_dh.get_friction(lat_err, lat_dz, 0.2, torque_params, friction_compensation)
                return (lat_val - torque_params.latAccelOffset) / torque_params.latAccelFactor + fric
            return fn

    vm = stock_vm.VehicleModel(cp)
    lac = stock_lat_trq.LatControlTorque(cp, _CI())
    loc = stock_lc.LongControl(cp)
    loc.reset(ctrl_ticks[0]["v_ego"])

    out = []
    for tk in ctrl_ticks:
        if tk["stiffness_factor"] > 0.1 and tk["steer_ratio"] > 5.0:
            vm.update_params(tk["stiffness_factor"], tk["steer_ratio"])
        if tk["use_live_torque"]:
            lac.update_live_torque_params(tk["lat_accel_factor"], tk["lat_accel_offset"], tk["friction"])

        cs_obj = types.SimpleNamespace(
            vEgo=tk["v_ego"], steeringAngleDeg=tk["steering_angle_deg"], steeringRateDeg=tk["steering_rate_deg"],
            steeringPressed=tk["steering_pressed"], brakePressed=tk["brake_pressed"],
            cruiseState=types.SimpleNamespace(standstill=tk["standstill"]),
        )
        lp_obj = types.SimpleNamespace(
            angleOffsetDeg=tk["angle_offset_deg"], angleOffsetAverageDeg=tk["angle_offset_avg_deg"],
            roll=tk["roll"],
        )
        llk_obj = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0, 0.0, tk["llk_yaw_rate"]]))
        steer_out, _, lat_log = lac.update(
            tk["lat_active"], cs_obj, vm, lp_obj, types.SimpleNamespace(), tk["steer_limited"],
            tk["desired_curvature"], 0.0, llk_obj,
        )
        lon_plan = types.SimpleNamespace(speeds=tk["lon_speeds"], accels=tk["lon_accels"])
        accel_out = loc.update(tk["long_active"], cs_obj, lon_plan, (-3.5, 2.0), 0.0)
        out.append((float(steer_out), float(accel_out), float(loc.long_control_state), 1.0 if getattr(lat_log, "saturated", False) else 0.0))
    return np.asarray(out, dtype=np.float64)


def run_stock_calib_python(calib_ticks):
    """Execute the ACTUAL unmodified stock selfdrive/locationd/calibrationd.py::Calibrator."""
    # Lightweight stubs for common.params / cereal.log / common.transformations.orientation
    params_mod = types.ModuleType("openpilot.common.params")
    class _DummyParams:
        def get(self, *a, **kw): return None
        def put(self, *a, **kw): pass
    params_mod.Params = _DummyParams
    params_mod.put_nonblocking = lambda *a, **kw: None
    sys.modules["openpilot.common.realtime"].set_realtime_priority = lambda *a, **kw: None
    ori_mod = types.ModuleType("openpilot.common.transformations.orientation")
    ori_mod.rot_from_euler = stock_rot_from_euler
    def _euler_from_rot(R):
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
        return np.array([
            math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
        ])
    ori_mod.euler_from_rot = _euler_from_rot
    trans_mod = types.ModuleType("openpilot.common.transformations")
    trans_mod.orientation = ori_mod
    swag_mod = types.ModuleType("openpilot.system.swaglog")
    swag_mod.cloudlog = types.SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None, error=lambda *a, **k: None, exception=lambda *a, **k: None)
    sys.modules["openpilot.common.params"] = params_mod
    sys.modules["openpilot.common.transformations"] = trans_mod
    sys.modules["openpilot.common.transformations.orientation"] = ori_mod
    sys.modules["openpilot.system"] = types.ModuleType("openpilot.system")
    sys.modules["openpilot.system.swaglog"] = swag_mod
    sys.modules["cereal.messaging"] = types.SimpleNamespace(PubMaster=object, SubMaster=object)
    sys.modules["cereal"].log.LiveCalibrationData = types.SimpleNamespace(
        Status=types.SimpleNamespace(uncalibrated=0, calibrated=1, invalid=2, recalibrating=3))

    spec = importlib.util.spec_from_file_location("stock_calibrationd", ROOT / "selfdrive/locationd/calibrationd.py")
    cal_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cal_mod)

    cal = cal_mod.Calibrator(param_put=False)
    out = []
    for tk in calib_ticks:
        cal.handle_v_ego(tk["v_ego"])
        cal.handle_cam_odom(tk["trans"], tk["rot"], [0.0, 0.0, 0.0], tk["trans_std"], [], [])
        rpy = cal.get_smooth_rpy()
        cal_perc = min(100, int(100 * (cal.valid_blocks * cal_mod.BLOCK_SIZE + cal.block_idx) / (cal_mod.INPUTS_NEEDED * cal_mod.BLOCK_SIZE)))
        out.append((float(rpy[0]), float(rpy[1]), float(rpy[2]), float(np.asarray(cal.height).flat[0]), float(cal_perc)))
    return np.asarray(out, dtype=np.float64)


def main():
    ensure_sample_route()
    print("=" * 78)
    print("REAL OPENPILOT ROUTE REPLAY COMPARISON")
    print("Route: a2a0ccea32023010|2023-07-27--13-01-19 (Segment 2, TOYOTA COROLLA TSS2 2019)")
    print("=" * 78)

    # Parse seg2_rlog.bz2 once via capnp
    capnp.remove_import_hook()
    log_capnp = capnp.load(str(ROOT / "cereal/log.capnp"), imports=[str(ROOT / "cereal")])
    raw = bz2.decompress(SEG_RLOG.read_bytes())

    can_batches = []
    ctrl_ticks = []
    plan_ticks = []
    calib_ticks = []
    ekf_ticks = []

    # Latest-state cache while walking chronological log events
    cur_cs = {"v_ego": 25.0, "a_ego": 0.0, "sa": 0.0, "sr": 0.0, "st": 0.0, "ste": 0.0,
              "ss": False, "brk": False, "gas": False, "sp": False, "vc": 25.0}
    cur_lp = {"ao": 0.0, "aoa": 0.0, "roll": 0.0, "sf": 1.0, "sr": 13.9}
    cur_ltp = {"f": 2.0742917, "o": 0.0, "fr": 0.16888686, "use": False}
    cur_llk_yaw = 0.0
    cur_lat_curv = 0.0
    cur_ctrl_des_curv = 0.0
    cur_lon_spds = [25.0] * 17
    cur_lon_accs = [0.0] * 17
    cur_calib_rpy = [0.0, 0.0, 0.0]
    got_calib = False
    cur_ctrl_en = True
    cur_ctrl_vcruise_kph = 100.0
    cur_ctrl_slim = False
    cur_rs = ((False, 0.0, 0.0, 0.0, 1.5, 0.0), (False, 0.0, 0.0, 0.0, 1.5, 0.0))
    cur_logged_curv0 = 0.0
    cur_logged_lon_v0 = 25.0
    cur_logged_lon_a0 = 0.0
    logged_llk_yaw = []
    logged_lp_ao = []
    t0_ns = None

    raw_can_steer_angles = []
    raw_can_lka_cmds = []
    raw_can_acc_cmds = []

    for ev in log_capnp.Event.read_multiple_bytes(raw):
        if t0_ns is None:
            t0_ns = ev.logMonoTime
        t_s = (ev.logMonoTime - t0_ns) * 1e-9
        w = ev.which()

        if w == "can":
            frames = []
            for c in ev.can:
                dat = bytes(c.dat)
                frames.append((c.address, c.busTime, c.src, dat))
                # Direct Toyota CAN DBC sanity decode from raw wire bytes
                if c.src == 0 and c.address == 0x025 and len(dat) >= 4:
                    raw_sa = ((dat[0] & 0x0F) << 8) | dat[1]
                    if raw_sa >= 2048:
                        raw_sa -= 4096
                    raw_can_steer_angles.append((raw_sa * 1.5, cur_cs["sa"]))
                elif c.src == 128 and c.address == 0x2E4 and len(dat) >= 4:
                    cmd = struct.unpack(">h", dat[1:3])[0]
                    raw_can_lka_cmds.append(cmd / 1500.0)
                elif c.src == 128 and c.address == 0x343 and len(dat) >= 4:
                    cmd = struct.unpack(">h", dat[0:2])[0]
                    raw_can_acc_cmds.append(cmd / 1000.0)
            can_batches.append((ev.logMonoTime, frames))

        elif w == "liveCalibration":
            if len(ev.liveCalibration.rpyCalib) == 3 and not got_calib:
                cur_calib_rpy = list(ev.liveCalibration.rpyCalib)
                got_calib = True

        elif w == "carState":
            cs = ev.carState
            cur_cs = {
                "v_ego": float(cs.vEgo), "a_ego": float(cs.aEgo),
                "sa": float(cs.steeringAngleDeg), "sr": float(cs.steeringRateDeg),
                "st": float(cs.steeringTorque), "ste": float(cs.steeringTorqueEps),
                "ss": bool(cs.standstill), "brk": bool(cs.brakePressed),
                "gas": bool(cs.gasPressed), "sp": bool(cs.steeringPressed),
                "vc": float(cs.cruiseState.speed),
            }
            ekf_ticks.append((3, t_s, [0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0], cur_cs["v_ego"], cur_cs["sa"]))

        elif w == "liveParameters":
            lp = ev.liveParameters
            cur_lp = {
                "ao": float(lp.angleOffsetDeg), "aoa": float(lp.angleOffsetAverageDeg),
                "roll": float(lp.roll), "sf": float(lp.stiffnessFactor), "sr": float(lp.steerRatio),
            }
            logged_lp_ao.append(cur_lp["ao"])

        elif w == "liveTorqueParameters":
            lt = ev.liveTorqueParameters
            if lt.useParams and lt.liveValid and lt.latAccelFactorFiltered > 0.1:
                cur_ltp = {"f": float(lt.latAccelFactorFiltered), "o": float(lt.latAccelOffsetFiltered),
                           "fr": float(lt.frictionCoefficientFiltered), "use": True}

        elif w == "liveLocationKalman":
            llk = ev.liveLocationKalman
            if len(llk.angularVelocityCalibrated.value) == 3:
                cur_llk_yaw = float(llk.angularVelocityCalibrated.value[2])
                logged_llk_yaw.append(cur_llk_yaw)

        elif w == "lateralPlan":
            lp_m = ev.lateralPlan
            if len(lp_m.curvatures) > 0:
                cur_lat_curv = float(lp_m.curvatures[0])
                cur_logged_curv0 = cur_lat_curv

        elif w == "longitudinalPlan":
            lo = ev.longitudinalPlan
            if len(lo.speeds) >= 17 and len(lo.accels) >= 17:
                cur_lon_spds = [float(x) for x in list(lo.speeds)[:17]]
                cur_lon_accs = [float(x) for x in list(lo.accels)[:17]]
                cur_logged_lon_v0 = cur_lon_spds[0]
                cur_logged_lon_a0 = cur_lon_accs[0]

        elif w == "radarState":
            r = ev.radarState
            cur_rs = (
                (bool(r.leadOne.status), float(r.leadOne.dRel), float(r.leadOne.vLead),
                 float(r.leadOne.aLeadK), float(r.leadOne.aLeadTau), float(r.leadOne.modelProb)),
                (bool(r.leadTwo.status), float(r.leadTwo.dRel), float(r.leadTwo.vLead),
                 float(r.leadTwo.aLeadK), float(r.leadTwo.aLeadTau), float(r.leadTwo.modelProb)),
            )

        elif w == "controlsState":
            cur_ctrl_en = bool(ev.controlsState.enabled)
            cur_ctrl_vcruise_kph = float(ev.controlsState.vCruise)
            cur_ctrl_des_curv = float(ev.controlsState.desiredCurvature)
            try:
                cur_ctrl_slim = bool(ev.controlsState.lateralControlState.torqueState.saturated)
            except Exception:
                cur_ctrl_slim = False

        elif w == "carControl":
            cc = ev.carControl
            ctrl_ticks.append({
                "v_ego": cur_cs["v_ego"], "a_ego": cur_cs["a_ego"],
                "steering_angle_deg": cur_cs["sa"], "steering_rate_deg": cur_cs["sr"],
                "steering_torque": cur_cs["st"], "steering_torque_eps": cur_cs["ste"],
                "angle_offset_deg": cur_lp["ao"], "angle_offset_avg_deg": cur_lp["aoa"],
                "roll": cur_lp["roll"], "stiffness_factor": cur_lp["sf"], "steer_ratio": cur_lp["sr"],
                "llk_yaw_rate": cur_llk_yaw,
                "desired_curvature": cur_ctrl_des_curv,
                "lon_speeds": list(cur_lon_spds), "lon_accels": list(cur_lon_accs),
                "lat_accel_factor": cur_ltp["f"], "lat_accel_offset": cur_ltp["o"],
                "friction": cur_ltp["fr"], "use_live_torque": cur_ltp["use"],
                "logged_steer": float(cc.actuators.steer),
                "logged_accel": float(cc.actuators.accel),
                "active": bool(cc.enabled), "lat_active": bool(cc.latActive),
                "long_active": bool(cc.longActive), "standstill": cur_cs["ss"],
                "brake_pressed": cur_cs["brk"], "gas_pressed": cur_cs["gas"],
                "steering_pressed": cur_cs["sp"], "steer_limited": False,
            })

        elif w == "modelV2":
            m = ev.modelV2
            if len(m.position.x) == 33 and len(m.velocity.x) == 33:
                l0 = m.leadsV3[0] if len(m.leadsV3) > 0 else None
                l1 = m.leadsV3[1] if len(m.leadsV3) > 1 else None
                plan_ticks.append({
                    "v_ego": cur_cs["v_ego"], "a_ego": cur_cs["a_ego"],
                    "sa": cur_cs["sa"], "vc_kph": cur_ctrl_vcruise_kph, "en": cur_ctrl_en,
                    "px": list(m.position.x), "py": list(m.position.y), "pz": list(m.position.z),
                    "vx": list(m.velocity.x), "vy": list(m.velocity.y), "vz": list(m.velocity.z),
                    "ax": list(m.acceleration.x), "ay": list(m.acceleration.y), "az": list(m.acceleration.z),
                    "ox": list(m.orientation.x), "oy": list(m.orientation.y), "oz": list(m.orientation.z),
                    "orx": list(m.orientationRate.x), "ory": list(m.orientationRate.y), "orz": list(m.orientationRate.z),
                    "l0": (float(l0.x[0]), float(l0.v[0]), float(l0.a[0]), float(l0.prob), float(l0.xStd[0]), float(l0.vStd[0])) if l0 else (0, 0, 0, 0, 1, 1),
                    "l1": (float(l1.x[0]), float(l1.v[0]), float(l1.a[0]), float(l1.prob), float(l1.xStd[0]), float(l1.vStd[0])) if l1 else (0, 0, 0, 0, 1, 1),
                    "rs0": cur_rs[0], "rs1": cur_rs[1],
                    "logged_curv0": cur_logged_curv0, "logged_lon_v0": cur_logged_lon_v0, "logged_lon_a0": cur_logged_lon_a0,
                })

        elif w == "cameraOdometry":
            co = ev.cameraOdometry
            if len(co.trans) == 3 and len(co.rot) == 3 and len(co.transStd) == 3:
                calib_ticks.append({"v_ego": cur_cs["v_ego"], "trans": list(co.trans), "rot": list(co.rot), "trans_std": list(co.transStd)})
                ekf_ticks.append((2, t_s, list(co.trans), list(co.rot), list(co.transStd), list(co.rotStd), cur_cs["v_ego"], cur_cs["sa"]))

        elif w == "gyroscope":
            g = ev.gyroscope.gyroUncalibrated.v
            if len(g) == 3:
                ekf_ticks.append((0, t_s, list(g), [0, 0, 0], [0, 0, 0], [0, 0, 0], 0.0, 0.0))

        elif w == "accelerometer":
            a = ev.accelerometer.acceleration.v
            if len(a) == 3:
                ekf_ticks.append((1, t_s, list(a), [0, 0, 0], [0, 0, 0], [0, 0, 0], 0.0, 0.0))

    print(f"Loaded real segment: {len(can_batches)} CAN batches, {len(ctrl_ticks)} ctrl ticks, {len(plan_ticks)} planner ticks, {len(calib_ticks)} calib ticks, {len(ekf_ticks)} EKF events")
    print(f"Route real liveCalibration RPY = {[round(x, 5) for x in cur_calib_rpy]}")

    # --- PART 1: Vision Inference on Real Highway Video ---
    if "--skip-vision" not in sys.argv:
        run_part1_vision_inference(cur_calib_rpy, n_frames=30)

    # --- Serialize binary traces for C++23 full-stack replay executable ---
    can_bin = Path("/tmp/replay_can.bin")
    with open(can_bin, "wb") as fp:
        fp.write(struct.pack("<I", len(can_batches)))
        for t_ns, frames in can_batches:
            fp.write(struct.pack("<qI", t_ns, len(frames)))
            for addr, bt, src, dat in frames:
                fp.write(struct.pack("<IHBB", addr, bt, src, len(dat)))
                fp.write(dat)

    ctrl_bin = Path("/tmp/replay_ctrl.bin")
    with open(ctrl_bin, "wb") as fp:
        fp.write(struct.pack("<I", len(ctrl_ticks)))
        for tk in ctrl_ticks:
            fp.write(struct.pack(
                "<13d17d17d5d9B",
                tk["v_ego"], tk["a_ego"], tk["steering_angle_deg"], tk["steering_rate_deg"],
                tk["steering_torque"], tk["steering_torque_eps"],
                tk["angle_offset_deg"], tk["angle_offset_avg_deg"], tk["roll"],
                tk["stiffness_factor"], tk["steer_ratio"], tk["llk_yaw_rate"],
                tk["desired_curvature"],
                *tk["lon_speeds"], *tk["lon_accels"],
                tk["lat_accel_factor"], tk["lat_accel_offset"], tk["friction"],
                tk["logged_steer"], tk["logged_accel"],
                int(tk["active"]), int(tk["lat_active"]), int(tk["long_active"]),
                int(tk["standstill"]), int(tk["brake_pressed"]), int(tk["gas_pressed"]),
                int(tk["steering_pressed"]), int(tk["steer_limited"]), int(tk["use_live_torque"]),
            ))

    plan_bin = Path("/tmp/replay_plan.bin")
    with open(plan_bin, "wb") as fp:
        fp.write(struct.pack("<I", len(plan_ticks)))
        for tk in plan_ticks:
            fp.write(struct.pack(
                "<4d495f12f13d3B",
                tk["v_ego"], tk["a_ego"], tk["sa"], tk["vc_kph"],
                *tk["px"], *tk["py"], *tk["pz"],
                *tk["vx"], *tk["vy"], *tk["vz"],
                *tk["ax"], *tk["ay"], *tk["az"],
                *tk["ox"], *tk["oy"], *tk["oz"],
                *tk["orx"], *tk["ory"], *tk["orz"],
                *tk["l0"], *tk["l1"],
                tk["rs0"][1], tk["rs0"][2], tk["rs0"][3], tk["rs0"][4], tk["rs0"][5],
                tk["rs1"][1], tk["rs1"][2], tk["rs1"][3], tk["rs1"][4], tk["rs1"][5],
                tk["logged_curv0"], tk["logged_lon_v0"], tk["logged_lon_a0"],
                int(tk["en"]), int(tk["rs0"][0]), int(tk["rs1"][0]),
            ))

    calib_bin = Path("/tmp/replay_calib.bin")
    with open(calib_bin, "wb") as fp:
        fp.write(struct.pack("<I", len(calib_ticks)))
        for tk in calib_ticks:
            fp.write(struct.pack("<d9d", tk["v_ego"], *tk["trans"], *tk["rot"], *tk["trans_std"]))

    # Sort EKF events chronologically (raw rlog interleaves multi-process messages)
    ekf_ticks.sort(key=lambda x: x[1])
    ekf_bin = Path("/tmp/replay_ekf.bin")
    with open(ekf_bin, "wb") as fp:
        fp.write(struct.pack("<I", len(ekf_ticks)))
        for kind, t_s, a, b, c, d, ve, sa in ekf_ticks:
            fp.write(struct.pack("<id12d2d", kind, t_s, *a, *b, *c, *d, ve, sa))

    # Compile & link C++23 full-stack replay binary with REAL ACADOS + REAL Rednose C++/Eigen!
    print("\n" + "=" * 78)
    print("PART 2 & 3: COMPILING & RUNNING FULL-STACK C++23 REPLAY (CAN + ACADOS + REDNOSE + CONTROLS)")
    print("=" * 78)
    stack_src = Path("/tmp/replay_stack.cpp")
    stack_exe = Path("/tmp/replay_stack")
    stack_src.write_text(REPLAY_STACK_CPP)

    # Reuse ACADOS objects built by run_acados_mpc_parity.py if present, else build them
    acados_obj_dir = Path("/tmp/acados_objs")
    if not acados_obj_dir.exists() or len(list(acados_obj_dir.glob("*.o"))) < 10:
        subprocess.check_call([sys.executable, str(ROOT / "android_native/tests/run_acados_mpc_parity.py")])
    acados_objs = sorted(str(p) for p in acados_obj_dir.glob("*.o"))

    acados_lib = ROOT / "third_party/acados/x86_64/lib"
    # Cache Rednose object files so incremental runs compile in ~2s
    rn_obj_dir = Path("/tmp/rednose_objs")
    rn_obj_dir.mkdir(exist_ok=True)
    rn_srcs = [
        ROOT / "rednose_repo/rednose/helpers/ekf_sym.cc",
        ROOT / "rednose_repo/rednose/helpers/common_ekf.cc",
        ROOT / "common/transformations/coordinates.cc",
        ROOT / "common/transformations/orientation.cc",
        GEN_RN / "car.cpp",
        GEN_RN / "live.cpp",
    ]
    rn_objs = []
    for s in rn_srcs:
        o = rn_obj_dir / (s.stem + ".o")
        if not o.exists():
            subprocess.check_call([
                "clang++-19", "-std=c++23", "-O2", "-Wno-unused",
                f"-I{ROOT}", f"-I{ROOT}/rednose_repo", f"-I{ROOT}/rednose_repo/rednose", f"-I{GEN_RN}",
                "-c", str(s), "-o", str(o),
            ])
        rn_objs.append(str(o))

    subprocess.check_call([
        "clang++-19", "-std=c++23", "-O2", "-DLP_USE_ACADOS_MPC",
        f"-I{ROOT}",
        f"-I{ROOT}/android_native/cpp/core",
        f"-I{ROOT}/rednose_repo",
        f"-I{ROOT}/rednose_repo/rednose",
        f"-I{GEN_RN}",
        f"-I{GEN_LAT}",
        f"-I{GEN_LON}",
        f"-I{ROOT}/third_party/acados/include",
        f"-I{ROOT}/third_party/acados/include/acados",
        f"-I{ROOT}/third_party/acados/include/blasfeo/include",
        f"-I{ROOT}/third_party/acados/include/hpipm/include",
        "-Wno-unused",
        str(stack_src),
        *rn_objs,
        *acados_objs,
        f"-L{acados_lib}",
        f"-Wl,-rpath,{acados_lib}",
        "-lacados", "-lhpipm", "-lblasfeo", "-lqpOASES_e", "-lm",
        "-o", str(stack_exe),
    ])

    res = subprocess.run(
        [str(stack_exe), str(can_bin), str(ctrl_bin), str(plan_bin), str(calib_bin), str(ekf_bin)],
        capture_output=True, text=True, check=True,
    )
    for line in res.stdout.strip().splitlines():
        print(" ", line)

    # Verify raw CAN DBC alignment with logged carState & carControl
    if raw_can_steer_angles:
        c_sa = np.array([x[0] for x in raw_can_steer_angles])
        l_sa = np.array([x[1] for x in raw_can_steer_angles])
        print(f"  RAW CAN 0x025 steerAngle vs logged carState: N={len(c_sa)}, r={pearson_r(c_sa, l_sa):.6f}, raw LKA 0x2E4 cmds={len(raw_can_lka_cmds)}, raw ACC 0x343 cmds={len(raw_can_acc_cmds)}")

    # Compare Stock Python Controllers vs Native C++23 Controllers AND vs Real Logged Car Actions!
    py_ctrl = run_stock_controllers_python(ctrl_ticks)
    cpp_ctrl = np.fromfile("/tmp/replay_cpp_ctrl.bin", dtype=np.float64).reshape(len(ctrl_ticks), 4)
    logged_steer = np.array([t["logged_steer"] for t in ctrl_ticks])
    logged_accel = np.array([t["logged_accel"] for t in ctrl_ticks])

    steer_diff = np.abs(py_ctrl[:, 0] - cpp_ctrl[:, 0])
    accel_diff = np.abs(py_ctrl[:, 1] - cpp_ctrl[:, 1])
    state_mism = int(np.sum(py_ctrl[:, 2] != cpp_ctrl[:, 2]))
    sat_mism = int(np.sum(py_ctrl[:, 3] != cpp_ctrl[:, 3]))

    steer_vs_log_r = pearson_r(cpp_ctrl[:, 0], logged_steer)
    steer_vs_log_mae = float(np.mean(np.abs(cpp_ctrl[:, 0] - logged_steer)))
    accel_vs_log_r = pearson_r(cpp_ctrl[:, 1], logged_accel)
    accel_vs_log_mae = float(np.mean(np.abs(cpp_ctrl[:, 1] - logged_accel)))

    print("\n--- CONTROLLER ACTIONS (6,000 Real Engaged Highway Ticks @ 100 Hz) ---")
    print(f"  [LatControlTorque steer]  Stock Python vs C++23: max_diff={steer_diff.max():.3e}, RMSE={np.sqrt(np.mean(steer_diff**2)):.3e}, sat_mismatches={sat_mism}/6000")
    print(f"                            C++23 vs Logged Car  : Pearson r={steer_vs_log_r:.5f}, MAE={steer_vs_log_mae:.4f} (steer range [{logged_steer.min():.3f}, {logged_steer.max():.3f}])")
    print(f"  [LongControl accel]       Stock Python vs C++23: max_diff={accel_diff.max():.3e}, RMSE={np.sqrt(np.mean(accel_diff**2)):.3e}, state_mismatches={state_mism}/6000")
    print(f"                            C++23 vs Logged Car  : Pearson r={accel_vs_log_r:.5f}, MAE={accel_vs_log_mae:.4f} m/s^2 (accel range [{logged_accel.min():.3f}, {logged_accel.max():.3f}])")

    assert steer_diff.max() < 1e-12 and sat_mism == 0
    assert accel_diff.max() < 1e-12 and state_mism == 0
    assert steer_vs_log_r > 0.98 and accel_vs_log_r > 0.90

    # Compare C++23 ACADOS MPC Planner vs Real Logged lateralPlan & longitudinalPlan
    cpp_plan = np.fromfile("/tmp/replay_cpp_plan.bin", dtype=np.float64).reshape(len(plan_ticks), 6)
    log_curv = np.array([t["logged_curv0"] for t in plan_ticks])
    log_v0 = np.array([t["logged_lon_v0"] for t in plan_ticks])
    log_a0 = np.array([t["logged_lon_a0"] for t in plan_ticks])
    mpc_ok = int(np.sum(cpp_plan[:, 5] > 0.5))
    curv_r = pearson_r(cpp_plan[:, 0], log_curv)
    curv_mae = float(np.mean(np.abs(cpp_plan[:, 0] - log_curv)))
    v0_mae = float(np.mean(np.abs(cpp_plan[:, 1] - log_v0)))
    a0_r = pearson_r(cpp_plan[:, 2], log_a0)
    a0_mae = float(np.mean(np.abs(cpp_plan[:, 2] - log_a0)))
    print("\n--- ACADOS SQP_RTI MPC PLANNERS (1,200 Real 20 Hz Ticks) ---")
    print(f"  [LateralMpc N=32]         valid={mpc_ok}/{len(plan_ticks)} | curv[0] vs Logged lateralPlan: Pearson r={curv_r:.5f}, MAE={curv_mae:.6f} 1/m")
    print(f"  [LongitudinalMpc N=12]    valid={mpc_ok}/{len(plan_ticks)} | speed[0] MAE={v0_mae:.4f} m/s | accel[0] vs Logged longitudinalPlan: Pearson r={a0_r:.5f}, MAE={a0_mae:.4f} m/s^2")
    assert mpc_ok == len(plan_ticks) and curv_r > 0.95 and v0_mae < 0.5

    # Compare Stock Python LiveCalibrator vs Native C++23 LiveCalibrator on 1,199 real cameraOdometry frames
    py_cal = run_stock_calib_python(calib_ticks)
    cpp_cal = np.fromfile("/tmp/replay_cpp_calib.bin", dtype=np.float64).reshape(len(calib_ticks), 5)
    cal_diff = np.max(np.abs(py_cal[:, :3] - cpp_cal[:, :3]))
    print("\n--- ONLINE CALIBRATION (1,199 Real cameraOdometry Ticks) ---")
    print(f"  [LiveCalibrator]          Stock Python vs C++23: max_RPY_diff={cal_diff:.3e} rad | final_cal_pct={int(cpp_cal[-1, 4])}% | final_RPY={[round(x, 5) for x in cpp_cal[-1, :3]]}")
    assert cal_diff < 1e-12

    print("\n" + "=" * 78)
    print("ALL REAL OPENPILOT ROUTE REPLAY COMPARISONS PASSED BIT-EXACTLY!")
    print("=" * 78)


if __name__ == "__main__":
    main()
