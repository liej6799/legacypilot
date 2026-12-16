#pragma once

#include <cstdint>
#include <string>

#include "camera_math.hpp"
#include "cl_loader.hpp"

namespace lp {

// Describes the exact GPU memory layout of a YUV420 camera buffer (I420, NV12, or NV21).
struct YuvBufferLayout {
  int width = 0;
  int height = 0;
  int y_offset = 0;
  int y_stride = 0;
  int u_offset = 0;
  int v_offset = 0;
  int uv_stride = 0;
  int uv_pixel_stride = 1;  // 1 = planar I420 (stock openpilot), 2 = semi-planar NV12/NV21 (Android Camera2)

  static constexpr YuvBufferLayout planar_i420(int w, int h) noexcept {
    const int y_sz = w * h;
    const int uv_sz = (w / 2) * (h / 2);
    return {w, h, 0, w, y_sz, y_sz + uv_sz, w / 2, 1};
  }

  static constexpr YuvBufferLayout semi_planar_nv12(int w, int h, int y_stride = 0, int uv_offset = 0, int uv_stride = 0) noexcept {
    const int ys = (y_stride > 0) ? y_stride : w;
    const int uvo = (uv_offset > 0) ? uv_offset : (ys * h);
    const int uvs = (uv_stride > 0) ? uv_stride : ys;
    return {w, h, 0, ys, uvo, uvo + 1, uvs, 2};
  }

  static constexpr YuvBufferLayout semi_planar_nv21(int w, int h, int y_stride = 0, int uv_offset = 0, int uv_stride = 0) noexcept {
    const int ys = (y_stride > 0) ? y_stride : w;
    const int uvo = (uv_offset > 0) ? uv_offset : (ys * h);
    const int uvs = (uv_stride > 0) ? uv_stride : ys;
    return {w, h, 0, ys, uvo + 1, uvo, uvs, 2};
  }
};

// GPU OpenCL preprocessor implementing exact stock openpilot transform.cl + loadyuv.cl
// Writes directly into Thneed's input_imgs cl_mem buffer with zero CPU copies.
class ClPreprocessor {
 public:
  ClPreprocessor() = default;
  ~ClPreprocessor() { destroy(); }

  ClPreprocessor(const ClPreprocessor&) = delete;
  ClPreprocessor& operator=(const ClPreprocessor&) = delete;

  bool init(ClDeviceContext& cl, std::string* err_out = nullptr);
  void destroy();

  // Enqueues warpPerspective (planar I420 or semi-planar NV12/NV21) + temporal shift + loadyuv
  // directly into target_input_imgs_cl on the shared OpenCL queue.
  // No clFinish() is inserted here so Thneed kernels execute immediately in the same GPU queue!
  bool enqueue_yuv(cl_mem src_yuv_cl,
                   const YuvBufferLayout& layout,
                   const Mat3& projection,
                   cl_mem target_input_imgs_cl,
                   bool do_temporal_shift = true,
                   std::string* err_out = nullptr);

  // Zero-copy path when GLES3 already warped a camera External-OES texture (e.g. AFBC) into a
  // 512x256 RGBA8888 GPU buffer where R=Y, G=U, B=V (BT.601 full-range [0..255]).
  // Splits + shifts + packs directly into target_input_imgs_cl on the GPU.
  bool enqueue_warped_yuv_rgba(cl_mem warped_rgba_512x256_cl,
                               int row_stride_bytes,
                               cl_mem target_input_imgs_cl,
                               bool do_temporal_shift = true,
                               std::string* err_out = nullptr);

  // Zero-copy path using cl_khr_egl_image (works on BOTH Qualcomm Adreno & ARM Mali!).
  // Reads a 512x256 RGBA UNORM OpenCL image2d_t created via clCreateFromEGLImageKHR,
  // unpacks Y/U/V, shifts temporal slot, and packs directly into target_input_imgs_cl on GPU.
  bool enqueue_warped_yuv_egl_image(cl_mem warped_egl_image2d_cl,
                                    cl_mem target_input_imgs_cl,
                                    bool do_temporal_shift = true,
                                    std::string* err_out = nullptr);

 private:
  bool enqueue_loadyuv(cl_mem target_input_imgs_cl, bool do_temporal_shift, std::string* err_out);

  ClDeviceContext* cl_ = nullptr;
  cl_program prg_transform_ = nullptr;
  cl_program prg_loadyuv_ = nullptr;

  cl_kernel krnl_warp_planar_ = nullptr;
  cl_kernel krnl_warp_strided_ = nullptr;
  cl_kernel krnl_unpack_warped_rgba_ = nullptr;
  cl_kernel krnl_unpack_warped_img2d_ = nullptr;
  cl_kernel krnl_loadys_ = nullptr;
  cl_kernel krnl_loaduv_ = nullptr;
  cl_kernel krnl_copy_ = nullptr;

  cl_mem m_y_cl_ = nullptr;
  cl_mem m_uv_cl_ = nullptr;
  cl_mem y_cl_ = nullptr;
  cl_mem u_cl_ = nullptr;
  cl_mem v_cl_ = nullptr;

  // Persistent host staging for non-blocking CL_FALSE matrix uploads
  Mat3 m_y_host_{};
  Mat3 m_uv_host_{};
};

}  // namespace lp
