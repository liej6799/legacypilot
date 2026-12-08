/*
 * Direct MediaTek CAMSV -> Mali-G610 Zero-Copy OpenCL -> VisionIPC camerad
 * for Infinix GT 20 Pro (X6871 / MT6895) in legacypilot.
 *
 * Zero-copy pipeline:
 *   sensor0 -> seninf-2 -> mtk-cam camsv-0 -> /dev/video151 (MTISP 10-bit RAW DMA-BUF)
 *     -> Mali-G610 OpenCL (clImportMemoryARM DMA-BUF -> DMA-BUF debayer + AWB + sRGB -> planar I420)
 *     -> VisionBuf (/dev/dma_heap/mtk_mm DMA-BUF, 1164x874 I420)
 *     -> VisionIPC (VISION_STREAM_ROAD) + cereal roadCameraState
 *
 * Falls back cleanly to 4-thread CPU debayer if Mali OpenCL / DMA-BUF import is unavailable
 * or if CAMSV_NO_GPU=1 is set.
 *
 * Environment overrides:
 *   CAMSV_SENSOR      sensor entity name (default: "sensor0")
 *   CAMSV_UNIT        camsv entity name  (default: "mtk-cam camsv-0")
 *   CAMSV_WIDTH       output I420 width  (default: 1164)
 *   CAMSV_HEIGHT      output I420 height (default: 874)
 *   CAMSV_TARGET_FPS  publish FPS        (default: 20, matching openpilot DT_MDL)
 *   CAMSV_FOCUS_DAC   "auto" for continuous autofocus (default), 0..1023 to lock, -1 to disable VCM
 *   CAMSV_EXP_MAX     max exposure lines (default: 4800 -> keeps full 30 fps)
 *   CAMSV_FLIP_180    set to 1 to rotate 180 deg if phone is mounted inverted
 *   CAMSV_NO_GPU      set to 1 to force 4-thread CPU debayer instead of Mali OpenCL
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <linux/ioctl.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <memory>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <thread>
#include <type_traits>
#include <unistd.h>
#include <vector>

#include "cereal/messaging/messaging.h"
#include "cereal/visionipc/visionipc_server.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/transformations/camera_intrinsics.h"

namespace {

/* ---- Self-contained DMA-Heap / DMA-Buf / MediaTek UAPI ---- */
struct dma_heap_alloc_data {
  uint64_t len;
  uint32_t fd;
  uint32_t fd_flags;
  uint64_t heap_flags;
};
#ifndef DMA_HEAP_IOCTL_ALLOC
#define DMA_HEAP_IOCTL_ALLOC _IOWR('H', 0x0, struct dma_heap_alloc_data)
#endif

struct dmabuf_sync_data {
  uint64_t flags;
};
#ifndef DMA_BUF_IOCTL_SYNC
#define DMA_BUF_SYNC_READ  (1ULL << 0)
#define DMA_BUF_SYNC_START (0ULL << 2)
#define DMA_BUF_SYNC_END   (1ULL << 2)
#define DMA_BUF_IOCTL_SYNC _IOW('b', 0, struct dmabuf_sync_data)
#endif

#ifndef MEDIA_IOC_REQUEST_ALLOC
#define MEDIA_IOC_REQUEST_ALLOC _IOR('|', 0x05, int)
#endif
#ifndef MEDIA_REQUEST_IOC_QUEUE
#define MEDIA_REQUEST_IOC_QUEUE _IO('|', 0x80)
#endif
#ifndef MEDIA_REQUEST_IOC_REINIT
#define MEDIA_REQUEST_IOC_REINIT _IO('|', 0x81)
#endif
#ifndef V4L2_BUF_FLAG_REQUEST_FD
#define V4L2_BUF_FLAG_REQUEST_FD 0x00800000
#endif

constexpr uint32_t kPixFmtMtispSbggr10 = v4l2_fourcc('M', 'B', 'B', 'A');
constexpr uint32_t kPixFmtMtispSgbrg10 = v4l2_fourcc('M', 'B', 'G', 'A');
constexpr uint32_t kPixFmtMtispSgrbg10 = v4l2_fourcc('M', 'B', 'g', 'A');
constexpr uint32_t kPixFmtMtispSrggb10 = v4l2_fourcc('M', 'B', 'R', 'A');

constexpr uint32_t kCidExposure        = 0x00980911U;
constexpr uint32_t kCidMtkMaxFps       = 0x00981bdeU;  // tenths of fps (200 = 20.0 fps)
constexpr uint32_t kCidMtkSensorPower  = 0x00981be9U;
constexpr uint32_t kCidFocusAbsolute   = 0x009a090aU;
constexpr int kDefaultFocusDac = 425;
constexpr int kMaxFocusDac = 1023;
constexpr uint32_t kCidAnalogueGain    = 0x009e0903U;

constexpr VisionStreamType kRoadStream = VISION_STREAM_ROAD;
constexpr char kRoadState[] = "roadCameraState";
constexpr int kMaxEntities = 256;
constexpr int kDmaBufCount = 4;
constexpr int kVipcBufCount = 18;
constexpr int kBlackLevel = 64;

std::atomic<bool> g_exit{false};

void signal_handler(int) {
  g_exit = true;
}

int env_int(const char *name, int fallback) {
  const char *v = std::getenv(name);
  return (v && v[0]) ? std::atoi(v) : fallback;
}

const char *env_str(const char *name, const char *fallback) {
  const char *v = std::getenv(name);
  return (v && v[0]) ? v : fallback;
}

uint32_t mbus_to_mtisp_fourcc(uint32_t mbus_code) {
  switch (mbus_code & 0xffffU) {
    case 0x3007: return kPixFmtMtispSbggr10;
    case 0x300e: return kPixFmtMtispSgbrg10;
    case 0x300a: return kPixFmtMtispSgrbg10;
    case 0x300f: return kPixFmtMtispSrggb10;
    default:     return kPixFmtMtispSgbrg10;
  }
}

struct FrameStats {
  uint64_t sum_r = 0;
  uint64_t sum_g = 0;
  uint64_t sum_b = 0;
  uint64_t sum_y = 0;
  uint64_t count = 0;
};

/* ---- Minimal dynamic OpenCL + cl_arm_import_memory_dma_buf loader ---- */
using ocl_int = int32_t;
using ocl_uint = uint32_t;
using ocl_bitfield = uint64_t;
using ocl_mem_flags = ocl_bitfield;
using ocl_platform_id = void *;
using ocl_device_id = void *;
using ocl_context = void *;
using ocl_command_queue = void *;
using ocl_program = void *;
using ocl_kernel = void *;
using ocl_mem = void *;
using ocl_import_properties_arm = intptr_t;

constexpr ocl_bitfield kClDeviceTypeGpu = (1ULL << 2);
constexpr ocl_mem_flags kClMemReadWrite = (1ULL << 0);
constexpr ocl_mem_flags kClMemWriteOnly = (1ULL << 1);
constexpr ocl_mem_flags kClMemReadOnly  = (1ULL << 2);
constexpr intptr_t kClImportTypeArm       = 0x40B2;
constexpr intptr_t kClImportTypeDmaBufArm = 0x40B4;

static const char *kDebayerClKernelSrc = R"CL(
inline uchar to_srgb8(float v) {
  v = clamp(v, 0.0f, 1.0f);
  float s = (v <= 0.0031308f) ? (12.92f * v) : (1.055f * native_powr(v, 1.0f / 2.4f) - 0.055f);
  return convert_uchar_sat(s * 255.0f + 0.5f);
}

inline void sample_quad(__global const uchar *raw, uint hdr_off, uint bpl,
                        uint qx, uint qy, int bayer_mode,
                        float *out_r, float *out_g, float *out_b) {
  uint row0 = hdr_off + (qy * 2u) * bpl;
  uint row1 = row0 + bpl;
  uint grp = (qx >> 1u) * 5u;
  uint half_q = qx & 1u;

  uchar a0, a1, a2, a3, a4, b0, b1, b2, b3, b4;
  uint c00, c01, c10, c11;
  if (half_q == 0u) {
    a0 = raw[row0 + grp + 0u]; a1 = raw[row0 + grp + 1u]; a2 = raw[row0 + grp + 2u];
    b0 = raw[row1 + grp + 0u]; b1 = raw[row1 + grp + 1u]; b2 = raw[row1 + grp + 2u];
    c00 = (uint)a0 | (((uint)a1 & 3u) << 8u);
    c01 = ((uint)a1 >> 2u) | (((uint)a2 & 15u) << 6u);
    c10 = (uint)b0 | (((uint)b1 & 3u) << 8u);
    c11 = ((uint)b1 >> 2u) | (((uint)b2 & 15u) << 6u);
  } else {
    a2 = raw[row0 + grp + 2u]; a3 = raw[row0 + grp + 3u]; a4 = raw[row0 + grp + 4u];
    b2 = raw[row1 + grp + 2u]; b3 = raw[row1 + grp + 3u]; b4 = raw[row1 + grp + 4u];
    c00 = ((uint)a2 >> 4u) | (((uint)a3 & 63u) << 4u);
    c01 = ((uint)a3 >> 6u) | ((uint)a4 << 2u);
    c10 = ((uint)b2 >> 4u) | (((uint)b3 & 63u) << 4u);
    c11 = ((uint)b3 >> 6u) | ((uint)b4 << 2u);
  }

  uint rr, rg, rb;
  if (bayer_mode == 0) {         // GBRG (MBGA)
    rg = (c00 + c11) >> 1u; rb = c01; rr = c10;
  } else if (bayer_mode == 1) {  // RGGB (MBRA)
    rr = c00; rg = (c01 + c10) >> 1u; rb = c11;
  } else {                       // BGGR (MBBA)
    rb = c00; rg = (c01 + c10) >> 1u; rr = c11;
  }

  *out_r = max(0.0f, (float)rr - 64.0f);
  *out_g = max(0.0f, (float)rg - 64.0f);
  *out_b = max(0.0f, (float)rb - 64.0f);
}

__kernel void raw10_to_i420(
    __global const uchar *raw,
    __global uchar *yuv,
    __global uint *stats,
    uint hdr_off, uint raw_w, uint raw_h, uint bpl, int bayer_mode,
    uint out_w, uint out_h, uint u_offset, uint v_offset,
    float gain_r, float gain_g, float gain_b, int flip180) {

  uint px = get_global_id(0);  // 0 .. out_w/2 - 1
  uint py = get_global_id(1);  // 0 .. out_h/2 - 1
  uint uv_w = out_w >> 1u;
  uint uv_h = out_h >> 1u;
  if (px >= uv_w || py >= uv_h) return;

  uint quad_w = raw_w >> 1u;
  uint quad_h = raw_h >> 1u;
  int direct_crop = (out_w <= quad_w && out_h <= quad_h && out_w >= 1600u) ? 1 : 0;
  uint crop_qx = direct_crop ? ((quad_w - out_w) >> 1u) : 0u;
  uint crop_qy = direct_crop ? ((quad_h - out_h) >> 1u) : 0u;

  float inv_range = 1.0f / 959.0f;
  float u_acc = 0.0f, v_acc = 0.0f;
  float r00 = 0.0f, g00 = 0.0f, b00 = 0.0f;
  int y00_i = 16;

  for (uint sy = 0u; sy < 2u; sy++) {
    uint oy = py * 2u + sy;
    uint sy_eff = flip180 ? (out_h - 1u - oy) : oy;
    uint qy = direct_crop ? (crop_qy + sy_eff) : ((sy_eff * quad_h) / out_h);
    for (uint sx = 0u; sx < 2u; sx++) {
      uint ox = px * 2u + sx;
      uint sx_eff = flip180 ? (out_w - 1u - ox) : ox;
      uint qx = direct_crop ? (crop_qx + sx_eff) : ((sx_eff * quad_w) / out_w);

      float rr, rg, rb;
      sample_quad(raw, hdr_off, bpl, qx, qy, bayer_mode, &rr, &rg, &rb);

      int R = (int)to_srgb8(rr * inv_range * gain_r);
      int G = (int)to_srgb8(rg * inv_range * gain_g);
      int B = (int)to_srgb8(rb * inv_range * gain_b);

      int Y = ((66 * R + 129 * G + 25 * B + 128) >> 8) + 16;
      yuv[oy * out_w + ox] = (uchar)Y;

      if (sx == 0u && sy == 0u) {
        r00 = rr; g00 = rg; b00 = rb; y00_i = Y;
      }
      u_acc += (float)(((-38 * R - 74 * G + 112 * B + 128) >> 8) + 128);
      v_acc += (float)(((112 * R - 94 * G - 18 * B + 128) >> 8) + 128);
    }
  }

  uint uv_idx = py * uv_w + px;
  yuv[u_offset + uv_idx] = convert_uchar_sat(clamp(u_acc * 0.25f, 16.0f, 240.0f));
  yuv[v_offset + uv_idx] = convert_uchar_sat(clamp(v_acc * 0.25f, 16.0f, 240.0f));

  // Subsample 1 in 64 work-items (~9,000 samples) for AE/AWB stats
  if (((px & 7u) == 0u) && ((py & 7u) == 0u)) {
    atomic_add(&stats[0], (uint)r00);
    atomic_add(&stats[1], (uint)g00);
    atomic_add(&stats[2], (uint)b00);
    atomic_add(&stats[3], (uint)y00_i);
    atomic_add(&stats[4], 1u);
  }
}
)CL";

class MaliOpenClDebayer {
 public:
  ~MaliOpenClDebayer() { cleanup(); }

  bool init(const int *raw_fds, int num_raw, size_t raw_size,
            const int *vipc_fds, int num_vipc, size_t vipc_size) {
    lib_ = dlopen("/opt/mali/libmali-g29p1-cl.so", RTLD_LAZY);
    if (!lib_) lib_ = dlopen("libOpenCL.so.1", RTLD_LAZY);
    if (!lib_) return false;

    auto load = [&](auto &fn, const char *sym) -> bool {
      fn = reinterpret_cast<std::decay_t<decltype(fn)>>(dlsym(lib_, sym));
      return fn != nullptr;
    };

    if (!load(clGetPlatformIDs_, "clGetPlatformIDs") ||
        !load(clGetDeviceIDs_, "clGetDeviceIDs") ||
        !load(clCreateContext_, "clCreateContext") ||
        !load(clCreateCommandQueue_, "clCreateCommandQueue") ||
        !load(clCreateBuffer_, "clCreateBuffer") ||
        !load(clImportMemoryARM_, "clImportMemoryARM") ||
        !load(clCreateProgramWithSource_, "clCreateProgramWithSource") ||
        !load(clBuildProgram_, "clBuildProgram") ||
        !load(clCreateKernel_, "clCreateKernel") ||
        !load(clSetKernelArg_, "clSetKernelArg") ||
        !load(clEnqueueNDRangeKernel_, "clEnqueueNDRangeKernel") ||
        !load(clEnqueueWriteBuffer_, "clEnqueueWriteBuffer") ||
        !load(clEnqueueReadBuffer_, "clEnqueueReadBuffer") ||
        !load(clFinish_, "clFinish") ||
        !load(clReleaseMemObject_, "clReleaseMemObject") ||
        !load(clReleaseKernel_, "clReleaseKernel") ||
        !load(clReleaseProgram_, "clReleaseProgram") ||
        !load(clReleaseCommandQueue_, "clReleaseCommandQueue") ||
        !load(clReleaseContext_, "clReleaseContext")) {
      cleanup();
      return false;
    }

    ocl_platform_id plat = nullptr;
    ocl_device_id dev = nullptr;
    ocl_uint n = 0;
    if (clGetPlatformIDs_(1, &plat, &n) != 0 || n == 0) { cleanup(); return false; }
    if (clGetDeviceIDs_(plat, kClDeviceTypeGpu, 1, &dev, &n) != 0 || n == 0) { cleanup(); return false; }

    ocl_int st = 0;
    ctx_ = clCreateContext_(nullptr, 1, &dev, nullptr, nullptr, &st);
    if (!ctx_ || st != 0) { cleanup(); return false; }
    q_ = clCreateCommandQueue_(ctx_, dev, 0, &st);
    if (!q_ || st != 0) { cleanup(); return false; }

    const char *src = kDebayerClKernelSrc;
    size_t srclen = std::strlen(src);
    prog_ = clCreateProgramWithSource_(ctx_, 1, &src, &srclen, &st);
    if (!prog_ || st != 0) { cleanup(); return false; }
    if (clBuildProgram_(prog_, 1, &dev, "-cl-fast-relaxed-math", nullptr, nullptr) != 0) {
      cleanup();
      return false;
    }
    kern_ = clCreateKernel_(prog_, "raw10_to_i420", &st);
    if (!kern_ || st != 0) { cleanup(); return false; }

    stats_buf_ = clCreateBuffer_(ctx_, kClMemReadWrite, 5 * sizeof(uint32_t), nullptr, &st);
    if (!stats_buf_ || st != 0) { cleanup(); return false; }

    const ocl_import_properties_arm props[3] = {kClImportTypeArm, kClImportTypeDmaBufArm, 0};
    raw_mems_.resize(num_raw, nullptr);
    for (int i = 0; i < num_raw; i++) {
      int fd = raw_fds[i];
      raw_mems_[i] = clImportMemoryARM_(ctx_, kClMemReadOnly, props, &fd, raw_size, &st);
      if (!raw_mems_[i] || st != 0) {
        LOGW("Mali clImportMemoryARM failed for CAMSV DMA-BUF[%d]: st=%d", i, st);
        cleanup();
        return false;
      }
    }

    vipc_mems_.resize(num_vipc, nullptr);
    for (int i = 0; i < num_vipc; i++) {
      int fd = vipc_fds[i];
      vipc_mems_[i] = clImportMemoryARM_(ctx_, kClMemWriteOnly, props, &fd, vipc_size, &st);
      if (!vipc_mems_[i] || st != 0) {
        LOGW("Mali clImportMemoryARM failed for VisionBuf DMA-BUF[%d]: st=%d", i, st);
        cleanup();
        return false;
      }
    }

    ready_ = true;
    return true;
  }

  bool is_ready() const { return ready_; }

  FrameStats run(int raw_idx, int vipc_idx, uint32_t hdr_off,
                 uint32_t raw_w, uint32_t raw_h, uint32_t bpl, uint32_t fourcc,
                 uint32_t out_w, uint32_t out_h, uint32_t u_offset, uint32_t v_offset,
                 float gain_r, float gain_g, float gain_b, bool flip180) {
    uint32_t zeros[5] = {0, 0, 0, 0, 0};
    clEnqueueWriteBuffer_(q_, stats_buf_, 0, 0, sizeof(zeros), zeros, 0, nullptr, nullptr);

    int bayer_mode = (fourcc == kPixFmtMtispSgbrg10) ? 0 : (fourcc == kPixFmtMtispSrggb10 ? 1 : 2);
    int flip_i = flip180 ? 1 : 0;

    ocl_mem raw_m = raw_mems_[raw_idx];
    ocl_mem dst_m = vipc_mems_[vipc_idx];
    clSetKernelArg_(kern_, 0, sizeof(ocl_mem), &raw_m);
    clSetKernelArg_(kern_, 1, sizeof(ocl_mem), &dst_m);
    clSetKernelArg_(kern_, 2, sizeof(ocl_mem), &stats_buf_);
    clSetKernelArg_(kern_, 3, sizeof(uint32_t), &hdr_off);
    clSetKernelArg_(kern_, 4, sizeof(uint32_t), &raw_w);
    clSetKernelArg_(kern_, 5, sizeof(uint32_t), &raw_h);
    clSetKernelArg_(kern_, 6, sizeof(uint32_t), &bpl);
    clSetKernelArg_(kern_, 7, sizeof(int), &bayer_mode);
    clSetKernelArg_(kern_, 8, sizeof(uint32_t), &out_w);
    clSetKernelArg_(kern_, 9, sizeof(uint32_t), &out_h);
    clSetKernelArg_(kern_, 10, sizeof(uint32_t), &u_offset);
    clSetKernelArg_(kern_, 11, sizeof(uint32_t), &v_offset);
    clSetKernelArg_(kern_, 12, sizeof(float), &gain_r);
    clSetKernelArg_(kern_, 13, sizeof(float), &gain_g);
    clSetKernelArg_(kern_, 14, sizeof(float), &gain_b);
    clSetKernelArg_(kern_, 15, sizeof(int), &flip_i);

    size_t gws[2] = {((out_w / 2 + 15) / 16) * 16, ((out_h / 2 + 15) / 16) * 16};
    size_t lws[2] = {16, 16};
    clEnqueueNDRangeKernel_(q_, kern_, 2, nullptr, gws, lws, 0, nullptr, nullptr);

    uint32_t res[5] = {0, 0, 0, 0, 0};
    clEnqueueReadBuffer_(q_, stats_buf_, 1, 0, sizeof(res), res, 0, nullptr, nullptr);
    clFinish_(q_);

    FrameStats fs;
    fs.sum_r = res[0];
    fs.sum_g = res[1];
    fs.sum_b = res[2];
    fs.sum_y = res[3];
    fs.count = res[4];
    return fs;
  }

 private:
  void cleanup() {
    ready_ = false;
    for (auto m : raw_mems_) if (m && clReleaseMemObject_) clReleaseMemObject_(m);
    for (auto m : vipc_mems_) if (m && clReleaseMemObject_) clReleaseMemObject_(m);
    raw_mems_.clear();
    vipc_mems_.clear();
    if (stats_buf_ && clReleaseMemObject_) { clReleaseMemObject_(stats_buf_); stats_buf_ = nullptr; }
    if (kern_ && clReleaseKernel_) { clReleaseKernel_(kern_); kern_ = nullptr; }
    if (prog_ && clReleaseProgram_) { clReleaseProgram_(prog_); prog_ = nullptr; }
    if (q_ && clReleaseCommandQueue_) { clReleaseCommandQueue_(q_); q_ = nullptr; }
    if (ctx_ && clReleaseContext_) { clReleaseContext_(ctx_); ctx_ = nullptr; }
    if (lib_) { dlclose(lib_); lib_ = nullptr; }
  }

  void *lib_ = nullptr;
  bool ready_ = false;
  ocl_context ctx_ = nullptr;
  ocl_command_queue q_ = nullptr;
  ocl_program prog_ = nullptr;
  ocl_kernel kern_ = nullptr;
  ocl_mem stats_buf_ = nullptr;
  std::vector<ocl_mem> raw_mems_;
  std::vector<ocl_mem> vipc_mems_;

  ocl_int (*clGetPlatformIDs_)(ocl_uint, ocl_platform_id *, ocl_uint *) = nullptr;
  ocl_int (*clGetDeviceIDs_)(ocl_platform_id, ocl_bitfield, ocl_uint, ocl_device_id *, ocl_uint *) = nullptr;
  ocl_context (*clCreateContext_)(const intptr_t *, ocl_uint, const ocl_device_id *, void *, void *, ocl_int *) = nullptr;
  ocl_command_queue (*clCreateCommandQueue_)(ocl_context, ocl_device_id, ocl_bitfield, ocl_int *) = nullptr;
  ocl_mem (*clCreateBuffer_)(ocl_context, ocl_mem_flags, size_t, void *, ocl_int *) = nullptr;
  ocl_mem (*clImportMemoryARM_)(ocl_context, ocl_mem_flags, const ocl_import_properties_arm *, void *, size_t, ocl_int *) = nullptr;
  ocl_program (*clCreateProgramWithSource_)(ocl_context, ocl_uint, const char **, const size_t *, ocl_int *) = nullptr;
  ocl_int (*clBuildProgram_)(ocl_program, ocl_uint, const ocl_device_id *, const char *, void *, void *) = nullptr;
  ocl_kernel (*clCreateKernel_)(ocl_program, const char *, ocl_int *) = nullptr;
  ocl_int (*clSetKernelArg_)(ocl_kernel, ocl_uint, size_t, const void *) = nullptr;
  ocl_int (*clEnqueueNDRangeKernel_)(ocl_command_queue, ocl_kernel, ocl_uint, const size_t *, const size_t *, const size_t *, ocl_uint, const void *, void *) = nullptr;
  ocl_int (*clEnqueueWriteBuffer_)(ocl_command_queue, ocl_mem, ocl_uint, size_t, size_t, const void *, ocl_uint, const void *, void *) = nullptr;
  ocl_int (*clEnqueueReadBuffer_)(ocl_command_queue, ocl_mem, ocl_uint, size_t, size_t, void *, ocl_uint, const void *, void *) = nullptr;
  ocl_int (*clFinish_)(ocl_command_queue) = nullptr;
  ocl_int (*clReleaseMemObject_)(ocl_mem) = nullptr;
  ocl_int (*clReleaseKernel_)(ocl_kernel) = nullptr;
  ocl_int (*clReleaseProgram_)(ocl_program) = nullptr;
  ocl_int (*clReleaseCommandQueue_)(ocl_command_queue) = nullptr;
  ocl_int (*clReleaseContext_)(ocl_context) = nullptr;
};

/* ---- Media Controller & V4L2 helpers ---- */
struct EntityInfo {
  uint32_t id = 0;
  char name[36] = {};
  uint16_t pads = 0;
  uint16_t links = 0;
  char dev[64] = {};
};

bool find_dev_node(uint32_t maj, uint32_t minr, char *out, size_t out_sz) {
  out[0] = '\0';
  if (maj == 0) return false;
  DIR *d = opendir("/dev");
  if (!d) return false;
  struct dirent *de;
  while ((de = readdir(d)) != nullptr) {
    if (std::strncmp(de->d_name, "video", 5) != 0 &&
        std::strncmp(de->d_name, "v4l-subdev", 10) != 0)
      continue;
    if (std::strlen(de->d_name) >= 48) continue;
    char p[64];
    std::snprintf(p, sizeof(p), "/dev/%s", de->d_name);
    struct stat st;
    if (stat(p, &st) == 0 && major(st.st_rdev) == maj && minor(st.st_rdev) == minr) {
      std::strncpy(out, p, out_sz - 1);
      out[out_sz - 1] = '\0';
      closedir(d);
      return true;
    }
  }
  closedir(d);
  return false;
}

bool find_mtk_cam_media(char *out, size_t out_sz) {
  for (int i = 0; i < 16; i++) {
    char p[32];
    std::snprintf(p, sizeof(p), "/dev/media%d", i);
    int fd = open(p, O_RDWR);
    if (fd < 0) continue;
    struct media_device_info mdi = {};
    bool match = (ioctl(fd, MEDIA_IOC_DEVICE_INFO, &mdi) == 0 &&
                  std::strcmp(mdi.model, "mtk-cam") == 0);
    close(fd);
    if (match) {
      std::snprintf(out, out_sz, "%s", p);
      return true;
    }
  }
  return false;
}

int enum_entities(int mfd, EntityInfo *ents, int max_ents) {
  int n = 0;
  uint32_t id = MEDIA_ENT_ID_FLAG_NEXT;
  while (n < max_ents) {
    struct media_entity_desc ed = {};
    ed.id = id;
    if (ioctl(mfd, MEDIA_IOC_ENUM_ENTITIES, &ed) < 0) break;
    ents[n].id = ed.id;
    std::snprintf(ents[n].name, sizeof(ents[n].name), "%s", ed.name);
    ents[n].pads = ed.pads;
    ents[n].links = ed.links;
    find_dev_node(ed.dev.major, ed.dev.minor, ents[n].dev, sizeof(ents[n].dev));
    id = ed.id | MEDIA_ENT_ID_FLAG_NEXT;
    n++;
  }
  return n;
}

EntityInfo *find_by_name(EntityInfo *ents, int n, const char *name) {
  for (int i = 0; i < n; i++) if (std::strcmp(ents[i].name, name) == 0) return &ents[i];
  return nullptr;
}

EntityInfo *find_by_id(EntityInfo *ents, int n, uint32_t id) {
  for (int i = 0; i < n; i++) if (ents[i].id == id) return &ents[i];
  return nullptr;
}

int setup_link(int mfd, const struct media_link_desc *src, bool enable) {
  struct media_link_desc ld = *src;
  if (enable) ld.flags |= MEDIA_LNK_FL_ENABLED;
  else ld.flags &= ~MEDIA_LNK_FL_ENABLED;
  return ioctl(mfd, MEDIA_IOC_SETUP_LINK, &ld);
}

int subdev_set_fmt(int fd, uint32_t pad, uint32_t w, uint32_t h, uint32_t code,
                   uint32_t *ow = nullptr, uint32_t *oh = nullptr, uint32_t *oc = nullptr) {
  struct v4l2_subdev_format fmt = {};
  fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  fmt.pad = pad;
  fmt.format.width = w;
  fmt.format.height = h;
  fmt.format.code = code;
  fmt.format.field = V4L2_FIELD_NONE;
  int r = ioctl(fd, VIDIOC_SUBDEV_S_FMT, &fmt);
  if (r == 0) {
    if (ow) *ow = fmt.format.width;
    if (oh) *oh = fmt.format.height;
    if (oc) *oc = fmt.format.code;
  }
  return r;
}

int set_ctrl(int fd, uint32_t id, int32_t val) {
  struct v4l2_control c = {};
  c.id = id;
  c.value = val;
  return ioctl(fd, VIDIOC_S_CTRL, &c);
}

void dmabuf_sync(int fd, bool start) {
  struct dmabuf_sync_data s = {};
  s.flags = DMA_BUF_SYNC_READ | (start ? DMA_BUF_SYNC_START : DMA_BUF_SYNC_END);
  ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
}

class ContrastAutofocus {
public:
  void update(int fd, const VisionBuf &frame, bool gpu_debayer, uint64_t now) {
    if (phase == Phase::DISABLED || fd < 0) return;

    // Wait for exposure to settle initially, and for queued frames and lens motion after each move.
    if (frames_to_skip > 0) {
      --frames_to_skip;
      return;
    }

    if (phase == Phase::LOCKED) {
      if (now < next_sample) return;
      next_sample = now + 200000000ULL;
    }
    if (gpu_debayer) dmabuf_sync(frame.fd, true);
    const double frame_score = sharpness(frame);
    if (gpu_debayer) dmabuf_sync(frame.fd, false);

    if (phase == Phase::LOCKED) {
      monitor(fd, frame_score);
      return;
    }

    score_sum += frame_score;
    if (++sample_count < 3) return;

    const double score = score_sum / sample_count;
    if (score > best_score) {
      best_score = score;
      best_position = position;
    }

    switch (phase) {
      case Phase::REFERENCE:
        fallback_score = score;
        begin_coarse(fd, 0, kMaxFocusDac);
        break;
      case Phase::COARSE:
        if (position < scan_end) {
          move(fd, std::min(scan_end, position + scan_step));
        } else if (local_scan && (best_score < fallback_score * 1.10 ||
                                 best_position == scan_start || best_position == scan_end)) {
          local_scan = false;
          begin_coarse(fd, 0, kMaxFocusDac);
        } else {
          phase = Phase::FINE;
          const int radius = scan_step;
          scan_end = std::min(kMaxFocusDac, best_position + radius);
          move(fd, std::max(0, best_position - radius));
        }
        break;
      case Phase::FINE:
        if (position < scan_end) {
          move(fd, std::min(scan_end, position + 16));
        } else {
          finish(fd, best_score > fallback_score * 1.05 ? best_position : fallback_position, now);
        }
        break;
      case Phase::LOCKED:
      case Phase::DISABLED:
        break;
    }
  }

private:
  enum class Phase { REFERENCE, COARSE, FINE, LOCKED, DISABLED };

  void monitor(int fd, double score) {
    // Seed the reference with the actual image after returning to the selected position.
    if (reference_score > 0.0 && score < reference_score * 0.74) {
      if (++soft_samples < 5) return;
      LOGW("CAMSV autofocus detected sustained blur (sharpness %.1f, reference %.1f)", score, reference_score);
      fallback_score = score;
      fallback_position = position;
      best_score = 0.0;
      best_position = position;
      local_scan = true;
      begin_coarse(fd, std::max(0, position - 96), std::min(kMaxFocusDac, position + 96));
    } else {
      soft_samples = 0;
      reference_score = std::max(score, reference_score * 0.98 + score * 0.02);
    }
  }

  void begin_coarse(int fd, int start, int end) {
    phase = Phase::COARSE;
    scan_start = start;
    scan_end = end;
    scan_step = local_scan ? 32 : 64;
    move(fd, start);
  }

  static double sharpness(const VisionBuf &frame) {
    // Sample second differences in the center half of the luma image.
    const int width = frame.width;
    const int height = frame.height;
    const int stride = frame.stride;
    uint64_t sum = 0;
    uint32_t count = 0;
    for (int y = height / 4 + 2; y < height - height / 4 - 2; y += 4) {
      const uint8_t *row = frame.y + y * stride;
      for (int x = width / 4 + 2; x < width - width / 4 - 2; x += 4) {
        const int dx = row[x - 2] + row[x + 2] - 2 * row[x];
        const int dy = row[x - 2 * stride] + row[x + 2 * stride] - 2 * row[x];
        sum += dx * dx + dy * dy;
        ++count;
      }
    }
    return count > 0 ? static_cast<double>(sum) / count : 0.0;
  }

  void move(int fd, int next_position) {
    if (set_ctrl(fd, kCidFocusAbsolute, next_position) < 0) {
      LOGW("CAMSV autofocus could not move to DAC=%d: %s", next_position, std::strerror(errno));
      set_ctrl(fd, kCidFocusAbsolute, fallback_position);
      phase = Phase::DISABLED;
      return;
    }
    position = next_position;
    frames_to_skip = 6;
    score_sum = 0.0;
    sample_count = 0;
  }

  void finish(int fd, int selected, uint64_t now) {
    phase = Phase::LOCKED;
    move(fd, selected);
    if (phase == Phase::DISABLED) return;
    LOGW("CAMSV autofocus locked at DAC=%d (best sharpness %.1f, pre-scan %.1f)",
         selected, best_score, fallback_score);
    next_sample = now + 3000000000ULL;
    reference_score = 0.0;
    soft_samples = 0;
  }

  Phase phase = Phase::REFERENCE;
  int position = kDefaultFocusDac;
  int best_position = kDefaultFocusDac;
  int fallback_position = kDefaultFocusDac;
  int scan_start = 0;
  int scan_end = kMaxFocusDac;
  int scan_step = 64;
  int frames_to_skip = 12;
  int sample_count = 0;
  int soft_samples = 0;
  uint64_t next_sample = 0;
  double score_sum = 0.0;
  double best_score = 0.0;
  double fallback_score = 0.0;
  double reference_score = 0.0;
  bool local_scan = false;
};

/* ---- CPU Fallback LUT + 4-thread Debayer (Planar I420) ---- */
struct IspLut {
  uint8_t r[1024];
  uint8_t g[1024];
  uint8_t b[1024];

  void rebuild(float gain_r, float gain_g, float gain_b) {
    constexpr float inv_range = 1.0f / (1023.0f - kBlackLevel);
    for (int i = 0; i < 1024; i++) {
      float lin = std::max(0.0f, static_cast<float>(i - kBlackLevel)) * inv_range;
      auto to_srgb = [](float v) -> uint8_t {
        if (v <= 0.0f) return 0;
        if (v >= 1.0f) return 255;
        float s = (v <= 0.0031308f) ? (12.92f * v) : (1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f);
        int iv = static_cast<int>(s * 255.0f + 0.5f);
        return static_cast<uint8_t>(std::clamp(iv, 0, 255));
      };
      r[i] = to_srgb(lin * gain_r);
      g[i] = to_srgb(lin * gain_g);
      b[i] = to_srgb(lin * gain_b);
    }
  }
};

FrameStats debayer_cpu_fallback(const uint8_t *raw_base, uint32_t hdr_off,
                                uint32_t raw_w, uint32_t raw_h, uint32_t bpl,
                                uint32_t fourcc, uint8_t *dst_y, uint8_t *dst_u, uint8_t *dst_v,
                                uint32_t out_w, uint32_t out_h,
                                const IspLut &lut, bool flip180) {
  const uint8_t *raw = raw_base + hdr_off;
  const uint32_t quad_w = raw_w / 2;
  const uint32_t quad_h = raw_h / 2;
  const bool direct_crop = (out_w <= quad_w && out_h <= quad_h && out_w >= 1600);
  const uint32_t crop_qx = direct_crop ? ((quad_w - out_w) / 2) : 0;
  const uint32_t crop_qy = direct_crop ? ((quad_h - out_h) / 2) : 0;
  const bool is_gbrg = (fourcc == kPixFmtMtispSgbrg10);
  const bool is_rggb = (fourcc == kPixFmtMtispSrggb10);
  const uint32_t uv_w = out_w / 2;

  constexpr int kThreads = 4;
  std::array<FrameStats, kThreads> tstats;
  std::vector<std::thread> workers;
  workers.reserve(kThreads);

  auto worker_fn = [&](int tid) {
    const uint32_t row_pairs = out_h / 2;
    const uint32_t pair_start = (row_pairs * tid) / kThreads;
    const uint32_t pair_end = (row_pairs * (tid + 1)) / kThreads;
    FrameStats st;
    for (uint32_t py = pair_start; py < pair_end; py++) {
      for (uint32_t sub_y = 0; sub_y < 2; sub_y++) {
        const uint32_t oy = py * 2 + sub_y;
        const uint32_t sy_eff = flip180 ? (out_h - 1 - oy) : oy;
        const uint32_t qy = direct_crop ? (crop_qy + sy_eff) : ((sy_eff * quad_h) / out_h);
        const uint8_t *r0 = raw + static_cast<size_t>(qy * 2) * bpl;
        const uint8_t *r1 = r0 + bpl;
        uint8_t *y_row = dst_y + static_cast<size_t>(oy) * out_w;
        uint8_t *u_row = (sub_y == 0) ? (dst_u + static_cast<size_t>(py) * uv_w) : nullptr;
        uint8_t *v_row = (sub_y == 0) ? (dst_v + static_cast<size_t>(py) * uv_w) : nullptr;
        for (uint32_t ox = 0; ox < out_w; ox++) {
          const uint32_t sx_eff = flip180 ? (out_w - 1 - ox) : ox;
          const uint32_t qx = direct_crop ? (crop_qx + sx_eff) : ((sx_eff * quad_w) / out_w);
          const size_t grp = (qx >> 1) * 5;
          const uint8_t *a = r0 + grp;
          const uint8_t *b = r1 + grp;
          uint16_t c00, c01, c10, c11;
          if ((qx & 1) == 0) {
            c00 = static_cast<uint16_t>(a[0] | ((a[1] & 0x03) << 8));
            c01 = static_cast<uint16_t>((a[1] >> 2) | ((a[2] & 0x0f) << 6));
            c10 = static_cast<uint16_t>(b[0] | ((b[1] & 0x03) << 8));
            c11 = static_cast<uint16_t>((b[1] >> 2) | ((b[2] & 0x0f) << 6));
          } else {
            c00 = static_cast<uint16_t>((a[2] >> 4) | ((a[3] & 0x3f) << 4));
            c01 = static_cast<uint16_t>((a[3] >> 6) | (a[4] << 2));
            c10 = static_cast<uint16_t>((b[2] >> 4) | ((b[3] & 0x3f) << 4));
            c11 = static_cast<uint16_t>((b[3] >> 6) | (b[4] << 2));
          }
          uint16_t raw_r, raw_g, raw_b;
          if (is_gbrg) { raw_g = (c00 + c11) >> 1; raw_b = c01; raw_r = c10; }
          else if (is_rggb) { raw_r = c00; raw_g = (c01 + c10) >> 1; raw_b = c11; }
          else { raw_b = c00; raw_g = (c01 + c10) >> 1; raw_r = c11; }
          const int R = lut.r[raw_r], G = lut.g[raw_g], B = lut.b[raw_b];
          const int Y = ((66 * R + 129 * G + 25 * B + 128) >> 8) + 16;
          y_row[ox] = static_cast<uint8_t>(Y);
          if (u_row && ((ox & 1) == 0)) {
            const uint32_t ux = ox >> 1;
            u_row[ux] = static_cast<uint8_t>(std::clamp(((-38 * R - 74 * G + 112 * B + 128) >> 8) + 128, 16, 240));
            v_row[ux] = static_cast<uint8_t>(std::clamp(((112 * R - 94 * G - 18 * B + 128) >> 8) + 128, 16, 240));
            if ((py & 3) == 0 && (ox & 7) == 0) {
              st.sum_r += (raw_r > kBlackLevel) ? (raw_r - kBlackLevel) : 0;
              st.sum_g += (raw_g > kBlackLevel) ? (raw_g - kBlackLevel) : 0;
              st.sum_b += (raw_b > kBlackLevel) ? (raw_b - kBlackLevel) : 0;
              st.sum_y += static_cast<uint64_t>(Y);
              st.count++;
            }
          }
        }
      }
    }
    tstats[tid] = st;
  };
  for (int t = 0; t < kThreads; t++) workers.emplace_back(worker_fn, t);
  for (auto &w : workers) w.join();
  FrameStats total;
  for (const auto &s : tstats) {
    total.sum_r += s.sum_r; total.sum_g += s.sum_g; total.sum_b += s.sum_b;
    total.sum_y += s.sum_y; total.count += s.count;
  }
  return total;
}

void publish_camera_state(PubMaster &publisher, uint32_t frame_id,
                          uint64_t ts_sof, uint64_t ts_eof,
                          int32_t exposure_lines, int32_t gain_1024) {
  MessageBuilder message;
  auto state = message.initEvent().initRoadCameraState();
  state.setFrameId(frame_id);
  state.setFrameIdSensor(frame_id);
  state.setRequestId(frame_id);
  state.setTimestampSof(ts_sof);
  state.setTimestampEof(ts_eof);
  state.setIntegLines(std::max(0, exposure_lines));
  state.setGain(static_cast<float>(gain_1024) / 1024.0f);
  state.setProcessingTime(static_cast<float>(std::max(0.0, static_cast<double>(nanos_since_boot() - ts_eof) / 1e9)));
  auto transform = state.initTransform(9);
  transform.set(0, 1.0f);
  transform.set(4, 1.0f);
  transform.set(8, 1.0f);
  publisher.send(kRoadState, message);
}

}  // namespace

int main() {
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  const char *sensor_name = env_str("CAMSV_SENSOR", "sensor0");
  const char *camsv_name = env_str("CAMSV_UNIT", "mtk-cam camsv-0");
  const int width = env_int("CAMSV_WIDTH", COMMA_TWO_ROAD_WIDTH);
  const int height = env_int("CAMSV_HEIGHT", COMMA_TWO_ROAD_HEIGHT);
  if (width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0) {
    LOGE("CAMSV output dimensions must be positive and even for I420");
    return 1;
  }
  const uint32_t out_w = width;
  const uint32_t out_h = height;
  const int target_fps = std::clamp(env_int("CAMSV_TARGET_FPS", 20), 5, 30);
  const bool autofocus = std::strcmp(env_str("CAMSV_FOCUS_DAC", "auto"), "auto") == 0;
  const int focus_dac = autofocus ? kDefaultFocusDac : env_int("CAMSV_FOCUS_DAC", kDefaultFocusDac);
  const int exp_max = std::clamp(env_int("CAMSV_EXP_MAX", 4800), 200, 30000);
  const bool flip180 = (env_int("CAMSV_FLIP_180", 0) != 0);
  const bool no_gpu = (env_int("CAMSV_NO_GPU", 0) != 0);

  char media_path[64];
  if (!find_mtk_cam_media(media_path, sizeof(media_path))) {
    LOGE("mtk-cam media device not found (/dev/media4 missing?)");
    return 1;
  }

  int mfd = open(media_path, O_RDWR);
  if (mfd < 0) {
    LOGE("Failed to open %s: %s", media_path, std::strerror(errno));
    return 1;
  }

  EntityInfo ents[kMaxEntities];
  int nents = enum_entities(mfd, ents, kMaxEntities);

  char vdev_name[64];
  std::snprintf(vdev_name, sizeof(vdev_name), "%s main-stream", camsv_name);

  EntityInfo *s_ent = find_by_name(ents, nents, sensor_name);
  EntityInfo *c_ent = find_by_name(ents, nents, camsv_name);
  EntityInfo *v_ent = find_by_name(ents, nents, vdev_name);
  if (!s_ent || !c_ent || !v_ent) {
    LOGE("Missing mtk-cam entities (sensor=%s camsv=%s)", sensor_name, camsv_name);
    close(mfd);
    return 1;
  }

  struct media_pad_desc s_pads[4] = {};
  struct media_link_desc s_links[4] = {};
  struct media_links_enum mle = {};
  mle.entity = s_ent->id;
  mle.pads = s_pads;
  mle.links = s_links;
  if (ioctl(mfd, MEDIA_IOC_ENUM_LINKS, &mle) < 0 || s_ent->links == 0) {
    LOGE("MEDIA_IOC_ENUM_LINKS(%s) failed: %s", sensor_name, std::strerror(errno));
    close(mfd);
    return 1;
  }
  struct media_link_desc link_s2i = s_links[0];
  EntityInfo *i_ent = find_by_id(ents, nents, link_s2i.sink.entity);
  if (!i_ent) { close(mfd); return 1; }

  std::vector<struct media_pad_desc> i_pads(std::max<uint16_t>(1, i_ent->pads));
  std::vector<struct media_link_desc> i_links(std::max<uint16_t>(1, i_ent->links));
  mle = {};
  mle.entity = i_ent->id;
  mle.pads = i_pads.data();
  mle.links = i_links.data();
  if (ioctl(mfd, MEDIA_IOC_ENUM_LINKS, &mle) < 0) { close(mfd); return 1; }

  struct media_link_desc link_i2c = {};
  bool found_sv_link = false;
  for (uint16_t k = 0; k < i_ent->links; k++) {
    if ((i_links[k].flags & MEDIA_LNK_FL_ENABLED) && !(i_links[k].flags & MEDIA_LNK_FL_IMMUTABLE)) {
      setup_link(mfd, &i_links[k], false);
    }
    if (i_links[k].source.index == 1 && i_links[k].sink.entity == c_ent->id && i_links[k].sink.index == 0) {
      link_i2c = i_links[k];
      found_sv_link = true;
    }
  }
  if (!found_sv_link) { close(mfd); return 1; }

  int sfd = -1, ifd = -1, cfd = -1, vfd = -1, hfd = -1, vcm_fd = -1;
  int dbufs[kDmaBufCount] = {-1, -1, -1, -1};
  int rfds[kDmaBufCount] = {-1, -1, -1, -1};
  void *maps[kDmaBufCount] = {MAP_FAILED, MAP_FAILED, MAP_FAILED, MAP_FAILED};
  uint32_t sizeimage = 0;
  bool powered = false, streaming = false;
  int rc = 1;

  if (setup_link(mfd, &link_s2i, true) < 0 || setup_link(mfd, &link_i2c, true) < 0) {
    LOGE("MEDIA_IOC_SETUP_LINK failed: %s (is camerahalserver stopped?)", std::strerror(errno));
    goto cleanup;
  }

  sfd = open(s_ent->dev, O_RDWR);
  ifd = open(i_ent->dev, O_RDWR);
  cfd = open(c_ent->dev, O_RDWR);
  vfd = open(v_ent->dev, O_RDWR | O_NONBLOCK);
  if (sfd < 0 || ifd < 0 || cfd < 0 || vfd < 0) {
    LOGE("Failed opening camera nodes: %s", std::strerror(errno));
    goto cleanup;
  }

  if (set_ctrl(sfd, kCidMtkSensorPower, 1) < 0) {
    LOGE("S_CTRL(sensor_power=1) failed: %s", std::strerror(errno));
    goto cleanup;
  }
  powered = true;

  {
    struct v4l2_subdev_format gfmt = {};
    gfmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    gfmt.pad = 0;
    if (ioctl(sfd, VIDIOC_SUBDEV_G_FMT, &gfmt) < 0) goto cleanup;

    uint32_t sw = gfmt.format.width, sh = gfmt.format.height, sc = gfmt.format.code;
    if (subdev_set_fmt(sfd, 0, sw, sh, sc, &sw, &sh, &sc) < 0 ||
        subdev_set_fmt(ifd, 0, sw, sh, sc) < 0 ||
        subdev_set_fmt(ifd, 1, sw, sh, sc) < 0 ||
        subdev_set_fmt(cfd, 0, sw, sh, sc) < 0 ||
        subdev_set_fmt(cfd, 1, sw, sh, sc) < 0) {
      goto cleanup;
    }

    struct v4l2_format vfmt = {};
    vfmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    vfmt.fmt.pix_mp.width = sw;
    vfmt.fmt.pix_mp.height = sh;
    vfmt.fmt.pix_mp.pixelformat = mbus_to_mtisp_fourcc(sc);
    vfmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    vfmt.fmt.pix_mp.num_planes = 1;
    if (ioctl(vfd, VIDIOC_S_FMT, &vfmt) < 0) goto cleanup;

    const uint32_t raw_w = vfmt.fmt.pix_mp.width;
    const uint32_t raw_h = vfmt.fmt.pix_mp.height;
    const uint32_t raw_pix = vfmt.fmt.pix_mp.pixelformat;
    const uint32_t bpl = vfmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    sizeimage = vfmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    const uint32_t hdr_off = (sizeimage >= 24U + raw_h * bpl) ? 24U : 0U;

    hfd = open("/dev/dma_heap/mtk_mm", O_RDWR);
    if (hfd < 0) goto cleanup;

    for (int i = 0; i < kDmaBufCount; i++) {
      struct dma_heap_alloc_data alloc = {};
      alloc.len = sizeimage;
      alloc.fd_flags = O_RDWR | O_CLOEXEC;
      if (ioctl(hfd, DMA_HEAP_IOCTL_ALLOC, &alloc) < 0) goto cleanup;
      dbufs[i] = static_cast<int>(alloc.fd);
      maps[i] = mmap(nullptr, sizeimage, PROT_READ | PROT_WRITE, MAP_SHARED, dbufs[i], 0);
      if (maps[i] == MAP_FAILED) goto cleanup;
    }

    struct v4l2_requestbuffers rb = {};
    rb.count = kDmaBufCount;
    rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    rb.memory = V4L2_MEMORY_DMABUF;
    if (ioctl(vfd, VIDIOC_REQBUFS, &rb) < 0) goto cleanup;

    for (int i = 0; i < kDmaBufCount; i++) {
      if (ioctl(mfd, MEDIA_IOC_REQUEST_ALLOC, &rfds[i]) < 0) goto cleanup;
      struct v4l2_plane pl = {};
      struct v4l2_buffer vb = {};
      pl.length = sizeimage;
      pl.m.fd = dbufs[i];
      vb.index = static_cast<uint32_t>(i);
      vb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      vb.memory = V4L2_MEMORY_DMABUF;
      vb.flags = V4L2_BUF_FLAG_REQUEST_FD;
      vb.m.planes = &pl;
      vb.length = 1;
      vb.request_fd = rfds[i];
      if (ioctl(vfd, VIDIOC_QBUF, &vb) < 0 || ioctl(rfds[i], MEDIA_REQUEST_IOC_QUEUE) < 0) goto cleanup;
    }

    const uint32_t u_offset = out_w * out_h;
    const uint32_t v_offset = u_offset + (out_w / 2) * (out_h / 2);

    VisionIpcServer vipc("camerad");
    vipc.create_buffers(kRoadStream, kVipcBufCount, false, out_w, out_h);
    vipc.start_listener();
    PubMaster publisher(std::vector<const char *>{kRoadState});

    std::vector<VisionBuf *> vipc_bufs(kVipcBufCount, nullptr);
    int vipc_fds[kVipcBufCount];
    bool all_dmabuf = true;
    for (int i = 0; i < kVipcBufCount; i++) {
      VisionBuf *b = vipc.get_buffer(kRoadStream);
      vipc_bufs[b->idx] = b;
    }
    size_t vipc_mmap_len = vipc_bufs[0]->mmap_len;
    for (int i = 0; i < kVipcBufCount; i++) {
      vipc_fds[i] = vipc_bufs[i]->fd;
      if (vipc_bufs[i]->handle == 0) all_dmabuf = false;
    }

    // Try initializing zero-copy Mali-G610 OpenCL debayer (DMA-BUF -> DMA-BUF)
    MaliOpenClDebayer gpu_debayer;
    if (!no_gpu) {
      if (all_dmabuf && gpu_debayer.init(dbufs, kDmaBufCount, sizeimage, vipc_fds, kVipcBufCount, vipc_mmap_len)) {
        LOGW("Zero-copy Mali-G610 OpenCL debayer ENABLED (DMA-BUF -> DMA-BUF, %ux%u -> %ux%u I420)",
             raw_w, raw_h, out_w, out_h);
      } else {
        LOGW("Mali OpenCL DMA-BUF debayer unavailable (all_dmabuf=%d); falling back to 4-thread CPU debayer",
             all_dmabuf ? 1 : 0);
      }
    }

    enum v4l2_buf_type bt = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(vfd, VIDIOC_STREAMON, &bt) < 0) goto cleanup;
    streaming = true;

    ContrastAutofocus focus_scan;
    if (focus_dac >= 0) {
      vcm_fd = open("/dev/v4l-subdev1", O_RDWR);
      if (vcm_fd >= 0 && set_ctrl(vcm_fd, kCidFocusAbsolute, focus_dac) == 0) {
        if (autofocus) {
          LOGW("Starting CAMSV contrast autofocus from DAC=%d", focus_dac);
        } else {
          LOGW("Locked VCM focus DAC=%d on /dev/v4l-subdev1", focus_dac);
        }
      } else {
        LOGW("Could not set VCM focus DAC=%d on /dev/v4l-subdev1: %s", focus_dac, std::strerror(errno));
        if (vcm_fd >= 0) close(vcm_fd);
        vcm_fd = -1;
      }
    }

    float ae_ev = 4000.0f * 4.0f;
    int32_t cur_exp = std::min(exp_max, 4000);
    int32_t cur_gain = 4096;
    float awb_r = 1.38f;
    float awb_b = 2.05f;
    float dig_boost = 1.8f;
    IspLut lut;
    lut.rebuild(awb_r * dig_boost, dig_boost, awb_b * dig_boost);

    const uint64_t pub_period_ns = (target_fps >= 30) ? 0ULL : (1000000000ULL / target_fps);
    uint64_t next_pub_ns = 0;
    uint32_t pub_frame_id = 0;
    uint64_t sensor_frame_cnt = 0;

    if (target_fps > 0 && target_fps < 30) {
      set_ctrl(sfd, kCidMtkMaxFps, target_fps * 10);
    }

    while (!g_exit) {
      struct pollfd pfd = {.fd = vfd, .events = POLLIN | POLLERR, .revents = 0};
      int pr = poll(&pfd, 1, 2000);
      if (pr < 0) { if (errno == EINTR) continue; break; }
      if (pr == 0) continue;

      struct v4l2_plane pl = {};
      struct v4l2_buffer vb = {};
      vb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      vb.memory = V4L2_MEMORY_DMABUF;
      vb.m.planes = &pl;
      vb.length = 1;
      if (ioctl(vfd, VIDIOC_DQBUF, &vb) < 0) {
        if (errno == EAGAIN) continue;
        break;
      }

      const uint64_t ts_eof = nanos_since_boot();
      const uint64_t exp_ns = static_cast<uint64_t>(cur_exp) * 6850ULL;
      const uint64_t ts_sof = (ts_eof > exp_ns) ? (ts_eof - exp_ns) : ts_eof;
      const int idx = static_cast<int>(vb.index);

      // Phase-accumulator pacing: delivers exact target_fps (e.g. 20.0 Hz even if sensor runs at 30 Hz)
      bool should_publish = false;
      if (pub_period_ns == 0) {
        should_publish = true;
      } else if (next_pub_ns == 0) {
        should_publish = true;
        next_pub_ns = ts_eof + pub_period_ns;
      } else if (ts_eof + 10000000ULL >= next_pub_ns) {
        should_publish = true;
        next_pub_ns += pub_period_ns;
        if (next_pub_ns + pub_period_ns < ts_eof) next_pub_ns = ts_eof + pub_period_ns;
      }

      if (should_publish) {
        const int vipc_slot = static_cast<int>(pub_frame_id % kVipcBufCount);
        VisionBuf *vbuf = vipc_bufs[vipc_slot];

        FrameStats st;
        if (gpu_debayer.is_ready()) {
          st = gpu_debayer.run(idx, vipc_slot, hdr_off, raw_w, raw_h, bpl, raw_pix,
                               out_w, out_h, u_offset, v_offset,
                               awb_r * dig_boost, dig_boost, awb_b * dig_boost, flip180);
        } else {
          dmabuf_sync(dbufs[idx], true);
          st = debayer_cpu_fallback(static_cast<const uint8_t *>(maps[idx]), hdr_off,
                                    raw_w, raw_h, bpl, raw_pix,
                                    vbuf->y, vbuf->u, vbuf->v, out_w, out_h, lut, flip180);
          dmabuf_sync(dbufs[idx], false);
        }

        if (autofocus) focus_scan.update(vcm_fd, *vbuf, gpu_debayer.is_ready(), ts_eof);
        vbuf->set_frame_id(pub_frame_id);
        VisionIpcBufExtra extra = {
          .frame_id = pub_frame_id,
          .timestamp_sof = ts_sof,
          .timestamp_eof = ts_eof,
          .valid = true,
        };
        vipc.send(vbuf, &extra, !gpu_debayer.is_ready());
        publish_camera_state(publisher, pub_frame_id, ts_sof, ts_eof, cur_exp, cur_gain);
        pub_frame_id++;

        if (st.count > 0 && (sensor_frame_cnt == 0 || (pub_frame_id & 1) == 0)) {
          const float mean_y = static_cast<float>(st.sum_y) / static_cast<float>(st.count);
          const float mean_r = static_cast<float>(st.sum_r) / static_cast<float>(st.count) + 1.0f;
          const float mean_g = static_cast<float>(st.sum_g) / static_cast<float>(st.count) + 1.0f;
          const float mean_b = static_cast<float>(st.sum_b) / static_cast<float>(st.count) + 1.0f;

          const float ratio = std::clamp(115.0f / std::max(8.0f, mean_y), 0.65f, 1.55f);
          ae_ev = std::clamp(ae_ev * std::pow(ratio, 0.55f), 80.0f, static_cast<float>(exp_max) * 32.0f);

          int32_t new_exp = std::clamp(static_cast<int32_t>(ae_ev), 60, exp_max);
          float rem_gain = ae_ev / static_cast<float>(new_exp);
          int32_t new_gain = std::clamp(static_cast<int32_t>(rem_gain * 1024.0f), 1024, 32768);

          if (sensor_frame_cnt == 0 || std::abs(new_exp - cur_exp) > 8 || std::abs(new_gain - cur_gain) > 32) {
            cur_exp = new_exp;
            cur_gain = new_gain;
            set_ctrl(sfd, kCidExposure, cur_exp);
            set_ctrl(sfd, kCidAnalogueGain, cur_gain);
          }

          const float target_r = std::clamp(mean_g / mean_r, 0.85f, 2.5f);
          const float target_b = std::clamp(mean_g / mean_b, 0.85f, 2.8f);
          awb_r = 0.92f * awb_r + 0.08f * target_r;
          awb_b = 0.92f * awb_b + 0.08f * target_b;
          dig_boost = std::clamp(140.0f / std::max(30.0f, mean_g), 1.0f, 3.0f);
          if (!gpu_debayer.is_ready()) {
            lut.rebuild(awb_r * dig_boost, dig_boost, awb_b * dig_boost);
          }
        }
      }

      sensor_frame_cnt++;

      ioctl(rfds[idx], MEDIA_REQUEST_IOC_REINIT);
      struct v4l2_plane pl2 = {};
      struct v4l2_buffer vb2 = {};
      pl2.length = sizeimage;
      pl2.m.fd = dbufs[idx];
      vb2.index = static_cast<uint32_t>(idx);
      vb2.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      vb2.memory = V4L2_MEMORY_DMABUF;
      vb2.flags = V4L2_BUF_FLAG_REQUEST_FD;
      vb2.m.planes = &pl2;
      vb2.length = 1;
      vb2.request_fd = rfds[idx];
      if (ioctl(vfd, VIDIOC_QBUF, &vb2) < 0 || ioctl(rfds[idx], MEDIA_REQUEST_IOC_QUEUE) < 0) break;
    }
    rc = 0;
  }

cleanup:
  if (streaming && vfd >= 0) {
    enum v4l2_buf_type bt = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    ioctl(vfd, VIDIOC_STREAMOFF, &bt);
  }
  if (vcm_fd >= 0) {
    set_ctrl(vcm_fd, kCidFocusAbsolute, 0);
    close(vcm_fd);
  }
  if (powered && sfd >= 0) {
    set_ctrl(sfd, kCidMtkSensorPower, 0);
  }
  setup_link(mfd, &link_i2c, false);
  setup_link(mfd, &link_s2i, false);
  for (int i = 0; i < kDmaBufCount; i++) {
    if (maps[i] != MAP_FAILED) munmap(maps[i], sizeimage);
    if (rfds[i] >= 0) close(rfds[i]);
    if (dbufs[i] >= 0) close(dbufs[i]);
  }
  if (hfd >= 0) close(hfd);
  if (vfd >= 0) close(vfd);
  if (cfd >= 0) close(cfd);
  if (ifd >= 0) close(ifd);
  if (sfd >= 0) close(sfd);
  close(mfd);
  return rc;
}
