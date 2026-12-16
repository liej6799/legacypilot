#!/usr/bin/env python3
"""
Compile stock openpilot supercombo.onnx into a portable OpenCL C-source .thneed file.

Unlike tinygrad's default Thneed.save() which embeds device-specific OpenCL binaries,
this compiler embeds portable OpenCL C kernel source strings in jdat["programs"]
(and leaves jdat["binaries"] empty). The resulting .thneed runs identically on:
  - Ubuntu/Linux PC (PoCL / GPU OpenCL) for regression & parity testing
  - Android Mali-G610 / Adreno GPUs via the native NDK C++23 ThneedRunner
    (which caches compiled device binaries on disk for fast subsequent startups).
"""

import argparse
import io
import json
import os
import pathlib
import struct
import sys
import time

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
TINYGRAD_ROOT = REPO_ROOT / "tinygrad_repo"
sys.path.insert(0, str(TINYGRAD_ROOT))


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument(
      "--onnx",
      default=str(REPO_ROOT / "selfdrive/legacy_modeld/models/supercombo.onnx"),
      help="Path to stock supercombo.onnx",
  )
  parser.add_argument(
      "--out",
      default=str(REPO_ROOT / "android_native/app/app/src/main/assets/supercombo.thneed"),
      help="Output portable .thneed path",
  )
  parser.add_argument(
      "--fp32",
      action="store_true",
      help="Compile FP32 instead of FP16 (default is FP16 IMAGE=2 matching Mali-G610 20Hz)",
  )
  parser.add_argument(
      "--optlocal",
      action="store_true",
      help="Enable OPTLOCAL=1 local workgroup tuning (only enable when compiling directly on target GPU)",
  )
  args = parser.parse_args()

  # Set tinygrad env vars BEFORE importing tinygrad
  os.environ["OPT"] = os.environ.get("OPT", "99")
  os.environ["GPU"] = "1"
  os.environ["IMAGE"] = "2"
  os.environ["FLOAT16"] = "0" if args.fp32 else "1"
  os.environ["NATIVE_EXPLOG"] = "1"
  os.environ["VALIDHACKS"] = "1"
  os.environ["OPTLOCAL"] = "1" if args.optlocal else "0"
  os.environ["ENABLE_METHOD_CACHE"] = "1"
  os.environ["PYOPENCL_NO_CACHE"] = "1"

  import numpy as np
  import onnx
  import onnxruntime as ort
  import pyopencl as cl

  from extra.onnx import get_run_onnx
  from extra.thneed import Thneed
  from tinygrad.helpers import getenv
  from tinygrad.jit import TinyJit
  from tinygrad.ops import GlobalCounters
  from tinygrad.runtime.ops_gpu import CL, CLProgram
  from tinygrad.tensor import Tensor

  use_fp16 = getenv("FLOAT16", 0) != 0
  print(f"[compile_portable_thneed] ONNX: {args.onnx}")
  print(f"[compile_portable_thneed] OUT : {args.out}")
  print(f"[compile_portable_thneed] Mode: {'FP16' if use_fp16 else 'FP32'} IMAGE=2")

  Tensor.manual_seed(1337)
  Tensor.no_grad = True
  np.random.seed(1337)

  with open(args.onnx, "rb") as f:
    onnx_bytes = f.read()
  onnx_model = onnx.load(io.BytesIO(onnx_bytes))
  run_onnx = get_run_onnx(onnx_model)
  input_shapes = {
      inp.name: tuple(d.dim_value for d in inp.type.tensor_type.shape.dim)
      for inp in onnx_model.graph.input
  }
  print(f"[compile_portable_thneed] Inputs: {input_shapes}")

  inputs = {k: Tensor.randn(*shp, requires_grad=False) * 0.5 for k, shp in input_shapes.items()}
  np_inputs = {k: v.realize().numpy().astype(np.float32) for k, v in inputs.items()}

  @TinyJit
  def model_exec(**kw):
    ret = next(iter(run_onnx(kw).values()))
    GlobalCounters.reset()
    GlobalCounters.cache = []
    return ret.realize()

  t0 = time.monotonic()
  for i in range(2):
    print(f"[compile_portable_thneed] JIT pass {i + 1}/2 ...")
    tinygrad_out = model_exec(**inputs)
  print(f"[compile_portable_thneed] JIT done in {time.monotonic() - t0:.2f}s, kernels={len(model_exec.jit_cache)}")

  input_rawbuffers = {k: inputs[k].lazydata.realized.raw() for k in inputs.keys()}
  for (j, i), idx in model_exec.input_replace.items():
    model_exec.jit_cache[j][1][i] = input_rawbuffers[idx]

  cl_cache = []
  used_ops = 0
  for prg, kargs in model_exec.jit_cache:
    setattr(prg.clprg, "op_estimate", prg.op_estimate)
    setattr(prg.clprg, "prg", prg.prg)
    cl_cache.append((prg.clprg, [prg.global_size, prg.local_size, *[x._cl for x in kargs]]))
    used_ops += prg.op_estimate

  t = Thneed(cl_cache, {k: v._cl for k, v in input_rawbuffers.items()})

  # Build portable Thneed JSON with OpenCL C source programs (NO host binaries!)
  jdat = {"binaries": [], "programs": {}, "kernels": [], "objects": []}
  weights = []
  saved_objs = set()

  for prg, kargs in t.cl_cache:
    if prg.name not in jdat["programs"]:
      jdat["programs"][prg.name] = prg.prg

    targs, args_size = [], []
    argdtypes = prg.argdtypes if prg.argdtypes is not None else [None] * (len(kargs) - 2)
    for a, d in zip(kargs[2:], argdtypes):
      if d == np.int16:
        targs.append(struct.pack("H", a).decode("latin_1"))
        args_size.append(2)
      elif d == np.int32:
        targs.append(struct.pack("I", a).decode("latin_1"))
        args_size.append(4)
      elif isinstance(a, cl.LocalMemory):
        targs.append("")
        args_size.append(a.size)
      elif d is None:
        if getattr(a, "global_id", None) is None:
          setattr(a, "global_id", t.gobj)
          t.gobj += 1
        ptr = struct.pack("Q", a.global_id).decode("latin_1")
        if ptr not in saved_objs:
          if isinstance(a, cl.Buffer):
            needs_load = a in t.buffers_to_save
            jdat["objects"].append({
                "id": ptr,
                "arg_type": "float*",
                "needs_load": needs_load,
                "size": a.size,
            })
            if needs_load:
              data = np.empty(a.size // 4, dtype=np.float32)
              cl.enqueue_copy(CL.cl_queue, data, a, is_blocking=True)
              weights.append(data.tobytes())
          elif isinstance(a, cl.Image):
            needs_load = a in t.buffers_to_save
            row_pitch = (a.shape[0] * 4 * (2 if use_fp16 else 4) + 63) // 64 * 64
            size = row_pitch * a.shape[1]
            buf = cl.Buffer(CL.cl_ctx, cl.mem_flags.READ_WRITE, size=size * (2 if use_fp16 else 1))
            cl.enqueue_copy(CL.cl_queue, buf, b"\x00" * buf.size, is_blocking=True)
            CLProgram(
                "from_image_strided",
                """
                __kernel void from_image_strided(read_only image2d_t in, __global float4 *out, int row_pitch) {
                  const sampler_t smp = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP | CLK_FILTER_NEAREST;
                  int2 l;
                  l.y = get_global_id(1);
                  l.x = get_global_id(0);
                  out[l.y*row_pitch + l.x] = read_imagef(in, smp, l);
                }
                """,
                argdtypes=(None, None, np.int32),
            )(a.shape, None, a, buf, row_pitch // (4 * (2 if use_fp16 else 4)))
            jdat["objects"].append({
                "id": ptr,
                "needs_load": needs_load,
                "size": size,
                "arg_type": "image2d_t",
                "width": a.shape[0],
                "height": a.shape[1],
                "row_pitch": row_pitch,
                "float32": not use_fp16,
            })
            if needs_load:
              data = np.empty(size // (2 if use_fp16 else 4), dtype=np.float32)
              cl.enqueue_copy(CL.cl_queue, data, buf, is_blocking=True)
              if use_fp16:
                data = data.astype(np.float16)
              weights.append(data.tobytes())
          else:
            raise RuntimeError(f"Unknown OpenCL object type: {type(a)}")
          saved_objs.add(ptr)
        targs.append(ptr)
        args_size.append(8)
      else:
        raise RuntimeError(f"Unsupported arg dtype: {d}")

    jdat["kernels"].append({
        "name": prg.name,
        "work_dim": len(kargs[0]),
        "global_work_size": list(kargs[0]),
        "local_work_size": [0 for _ in kargs[0]] if kargs[1] is None else list(kargs[1]),
        "num_args": len(kargs) - 2,
        "args": targs,
        "args_size": args_size,
    })

  jdat["outputs"] = [{
      "buffer_id": struct.pack("Q", x.global_id).decode("latin_1"),
      "size": x.size,
  } for x in t.outputs]

  jdat["inputs"] = [{
      "buffer_id": struct.pack("Q", v.global_id).decode("latin_1"),
      "size": v.size,
      "name": k,
  } for k, v in t.inputs.items()][::-1]

  out_path = pathlib.Path(args.out)
  out_path.parent.mkdir(parents=True, exist_ok=True)
  jbytes = json.dumps(jdat, ensure_ascii=False).encode("latin_1")
  with open(out_path, "wb") as f:
    f.write(struct.pack("<I", len(jbytes)))
    f.write(jbytes)
    f.write(b"".join(weights))

  print(
      f"[compile_portable_thneed] Saved {out_path} ({out_path.stat().st_size / (1024*1024):.2f} MB), "
      f"programs={len(jdat['programs'])}, kernels={len(jdat['kernels'])}, "
      f"objects={len(jdat['objects'])}, GOPS={used_ops / 1e9:.2f}"
  )

  # Quick numerical check against ONNX Runtime
  thneed_out = tinygrad_out.numpy().astype(np.float32)
  sess = ort.InferenceSession(args.onnx, providers=["CPUExecutionProvider"])
  ort_out = sess.run(None, np_inputs)[0]
  diff = np.abs(thneed_out - ort_out)
  cos = float(np.dot(thneed_out.ravel(), ort_out.ravel()) / (np.linalg.norm(thneed_out) * np.linalg.norm(ort_out) + 1e-12))
  print(
      f"[compile_portable_thneed] Parity vs ONNX Runtime: "
      f"max_abs={diff.max():.6f}, mean_abs={diff.mean():.6f}, cosine={cos:.7f}"
  )


if __name__ == "__main__":
  main()
