#include "cl_preprocess.hpp"

#include <cstring>
#include <vector>

namespace lp {

namespace {

// Exact stock selfdrive/legacy_modeld/transforms/transform.cl + generalized strided NV12/NV21 kernel
// + warped RGBA->YUV unpacker for AFBC zero-copy GLES3->OpenCL interop.
constexpr const char* kTransformKernelSrc = R"CL(
#define INTER_BITS 5
#define INTER_TAB_SIZE (1 << INTER_BITS)
#define INTER_SCALE 1.f / INTER_TAB_SIZE

#define INTER_REMAP_COEF_BITS 15
#define INTER_REMAP_COEF_SCALE (1 << INTER_REMAP_COEF_BITS)

// Bit-exact match to stock selfdrive/legacy_modeld/transforms/transform.cl
__kernel void warpPerspective(__global const uchar * src,
                              int src_step, int src_offset, int src_rows, int src_cols,
                              __global uchar * dst,
                              int dst_step, int dst_offset, int dst_rows, int dst_cols,
                              __constant float * M)
{
    int dx = get_global_id(0);
    int dy = get_global_id(1);

    if (dx < dst_cols && dy < dst_rows)
    {
        float X0 = M[0] * dx + M[1] * dy + M[2];
        float Y0 = M[3] * dx + M[4] * dy + M[5];
        float W = M[6] * dx + M[7] * dy + M[8];
        W = W != 0.0f ? INTER_TAB_SIZE / W : 0.0f;
        int X = rint(X0 * W), Y = rint(Y0 * W);

        short sx = convert_short_sat(X >> INTER_BITS);
        short sy = convert_short_sat(Y >> INTER_BITS);
        short ay = (short)(Y & (INTER_TAB_SIZE - 1));
        short ax = (short)(X & (INTER_TAB_SIZE - 1));

        int v0 = (sx >= 0 && sx < src_cols && sy >= 0 && sy < src_rows) ?
            convert_int(src[mad24(sy, src_step, src_offset + sx)]) : 0;
        int v1 = (sx+1 >= 0 && sx+1 < src_cols && sy >= 0 && sy < src_rows) ?
            convert_int(src[mad24(sy, src_step, src_offset + (sx+1))]) : 0;
        int v2 = (sx >= 0 && sx < src_cols && sy+1 >= 0 && sy+1 < src_rows) ?
            convert_int(src[mad24(sy+1, src_step, src_offset + sx)]) : 0;
        int v3 = (sx+1 >= 0 && sx+1 < src_cols && sy+1 >= 0 && sy+1 < src_rows) ?
            convert_int(src[mad24(sy+1, src_step, src_offset + (sx+1))]) : 0;

        float taby = 1.f/INTER_TAB_SIZE*ay;
        float tabx = 1.f/INTER_TAB_SIZE*ax;

        int dst_index = mad24(dy, dst_step, dst_offset + dx);

        int itab0 = convert_short_sat_rte( (1.0f-taby)*(1.0f-tabx) * INTER_REMAP_COEF_SCALE );
        int itab1 = convert_short_sat_rte( (1.0f-taby)*tabx * INTER_REMAP_COEF_SCALE );
        int itab2 = convert_short_sat_rte( taby*(1.0f-tabx) * INTER_REMAP_COEF_SCALE );
        int itab3 = convert_short_sat_rte( taby*tabx * INTER_REMAP_COEF_SCALE );

        int val = v0 * itab0 +  v1 * itab1 + v2 * itab2 + v3 * itab3;

        uchar pix = convert_uchar_sat((val + (1 << (INTER_REMAP_COEF_BITS-1))) >> INTER_REMAP_COEF_BITS);
        dst[dst_index] = pix;
    }
}

// Same fixed-point bilinear math with arbitrary pixel_stride (supports NV12/NV21 UV interleaved planes)
__kernel void warpPerspectiveStrided(__global const uchar * src,
                                     int src_step, int src_offset, int src_pixel_stride,
                                     int src_rows, int src_cols,
                                     __global uchar * dst,
                                     int dst_step, int dst_offset, int dst_rows, int dst_cols,
                                     __constant float * M)
{
    int dx = get_global_id(0);
    int dy = get_global_id(1);

    if (dx < dst_cols && dy < dst_rows)
    {
        float X0 = M[0] * dx + M[1] * dy + M[2];
        float Y0 = M[3] * dx + M[4] * dy + M[5];
        float W = M[6] * dx + M[7] * dy + M[8];
        W = W != 0.0f ? INTER_TAB_SIZE / W : 0.0f;
        int X = rint(X0 * W), Y = rint(Y0 * W);

        short sx = convert_short_sat(X >> INTER_BITS);
        short sy = convert_short_sat(Y >> INTER_BITS);
        short ay = (short)(Y & (INTER_TAB_SIZE - 1));
        short ax = (short)(X & (INTER_TAB_SIZE - 1));

        int v0 = (sx >= 0 && sx < src_cols && sy >= 0 && sy < src_rows) ?
            convert_int(src[mad24(sy, src_step, src_offset + sx * src_pixel_stride)]) : 0;
        int v1 = (sx+1 >= 0 && sx+1 < src_cols && sy >= 0 && sy < src_rows) ?
            convert_int(src[mad24(sy, src_step, src_offset + (sx+1) * src_pixel_stride)]) : 0;
        int v2 = (sx >= 0 && sx < src_cols && sy+1 >= 0 && sy+1 < src_rows) ?
            convert_int(src[mad24(sy+1, src_step, src_offset + sx * src_pixel_stride)]) : 0;
        int v3 = (sx+1 >= 0 && sx+1 < src_cols && sy+1 >= 0 && sy+1 < src_rows) ?
            convert_int(src[mad24(sy+1, src_step, src_offset + (sx+1) * src_pixel_stride)]) : 0;

        float taby = 1.f/INTER_TAB_SIZE*ay;
        float tabx = 1.f/INTER_TAB_SIZE*ax;

        int dst_index = mad24(dy, dst_step, dst_offset + dx);

        int itab0 = convert_short_sat_rte( (1.0f-taby)*(1.0f-tabx) * INTER_REMAP_COEF_SCALE );
        int itab1 = convert_short_sat_rte( (1.0f-taby)*tabx * INTER_REMAP_COEF_SCALE );
        int itab2 = convert_short_sat_rte( taby*(1.0f-tabx) * INTER_REMAP_COEF_SCALE );
        int itab3 = convert_short_sat_rte( taby*tabx * INTER_REMAP_COEF_SCALE );

        int val = v0 * itab0 +  v1 * itab1 + v2 * itab2 + v3 * itab3;

        uchar pix = convert_uchar_sat((val + (1 << (INTER_REMAP_COEF_BITS-1))) >> INTER_REMAP_COEF_BITS);
        dst[dst_index] = pix;
    }
}

// Unpacks a 512x256 RGBA8888 buffer (where R=Y, G=U, B=V warped via GLES3 External-OES)
// into planar 512x256 Y and 256x128 U/V buffers for stock loadyuv.cl
__kernel void unpackWarpedYuvRgba(__global const uchar * src_rgba,
                                  int src_row_stride_bytes,
                                  __global uchar * out_y,
                                  __global uchar * out_u,
                                  __global uchar * out_v,
                                  int width, int height)
{
    int x = get_global_id(0);
    int y = get_global_id(1);
    if (x >= width || y >= height) return;

    int off = y * src_row_stride_bytes + x * 4;
    out_y[y * width + x] = src_rgba[off + 0];

    if (((x & 1) == 0) && ((y & 1) == 0)) {
        int off01 = y * src_row_stride_bytes + (x + 1) * 4;
        int off10 = (y + 1) * src_row_stride_bytes + x * 4;
        int off11 = (y + 1) * src_row_stride_bytes + (x + 1) * 4;

        int u_sum = (int)src_rgba[off + 1] + (int)src_rgba[off01 + 1] +
                    (int)src_rgba[off10 + 1] + (int)src_rgba[off11 + 1];
        int v_sum = (int)src_rgba[off + 2] + (int)src_rgba[off01 + 2] +
                    (int)src_rgba[off10 + 2] + (int)src_rgba[off11 + 2];

        int uv_idx = (y >> 1) * (width >> 1) + (x >> 1);
        out_u[uv_idx] = (uchar)((u_sum + 2) >> 2);
        out_v[uv_idx] = (uchar)((v_sum + 2) >> 2);
    }
}

// Unpacks a 512x256 RGBA UNORM OpenCL image2d_t imported via cl_khr_egl_image (Adreno & Mali)
__kernel void unpackWarpedYuvImage2D(read_only image2d_t src_img,
                                     __global uchar * out_y,
                                     __global uchar * out_u,
                                     __global uchar * out_v,
                                     int width, int height)
{
    const sampler_t smp = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP_TO_EDGE | CLK_FILTER_NEAREST;
    int x = get_global_id(0);
    int y = get_global_id(1);
    if (x >= width || y >= height) return;

    float4 p00 = read_imagef(src_img, smp, (int2)(x, y));
    out_y[y * width + x] = convert_uchar_sat_rte(p00.x * 255.0f);

    if (((x & 1) == 0) && ((y & 1) == 0)) {
        float4 p01 = read_imagef(src_img, smp, (int2)(x + 1, y));
        float4 p10 = read_imagef(src_img, smp, (int2)(x, y + 1));
        float4 p11 = read_imagef(src_img, smp, (int2)(x + 1, y + 1));

        float u_avg = 0.25f * (p00.y + p01.y + p10.y + p11.y);
        float v_avg = 0.25f * (p00.z + p01.z + p10.z + p11.z);

        int uv_idx = (y >> 1) * (width >> 1) + (x >> 1);
        out_u[uv_idx] = convert_uchar_sat_rte(u_avg * 255.0f);
        out_v[uv_idx] = convert_uchar_sat_rte(v_avg * 255.0f);
    }
}
)CL";

// Bit-exact match to stock selfdrive/legacy_modeld/transforms/loadyuv.cl
constexpr const char* kLoadYuvKernelSrc = R"CL(
#define UV_SIZE ((TRANSFORMED_WIDTH/2)*(TRANSFORMED_HEIGHT/2))

__kernel void loadys(__global uchar8 const * const Y,
                     __global float * out,
                     int out_offset)
{
    const int gid = get_global_id(0);
    const int ois = gid * 8;
    const int oy = ois / TRANSFORMED_WIDTH;
    const int ox = ois % TRANSFORMED_WIDTH;

    const uchar8 ys = Y[gid];
    const float8 ysf = convert_float8(ys);

    __global float* outy0;
    __global float* outy1;
    if ((oy & 1) == 0) {
      outy0 = out + out_offset; //y0
      outy1 = out + out_offset + UV_SIZE*2; //y2
    } else {
      outy0 = out + out_offset + UV_SIZE; //y1
      outy1 = out + out_offset + UV_SIZE*3; //y3
    }

    vstore4(ysf.s0246, 0, outy0 + (oy/2) * (TRANSFORMED_WIDTH/2) + ox/2);
    vstore4(ysf.s1357, 0, outy1 + (oy/2) * (TRANSFORMED_WIDTH/2) + ox/2);
}

__kernel void loaduv(__global uchar8 const * const in,
                     __global float8 * out,
                     int out_offset)
{
  const int gid = get_global_id(0);
  const uchar8 inv = in[gid];
  const float8 outv  = convert_float8(inv);
  out[gid + out_offset / 8] = outv;
}

__kernel void copy(__global float8 * inout,
                   int in_offset)
{
  const int gid = get_global_id(0);
  inout[gid] = inout[gid + in_offset / 8];
}
)CL";

cl_program build_program(ClDeviceContext& cl, const char* src, const char* opts, std::string* err_out) {
  cl_int err = CL_SUCCESS;
  const size_t len = std::strlen(src);
  cl_program prg = cl.api.clCreateProgramWithSource(cl.context, 1, &src, &len, &err);
  if (err != CL_SUCCESS || !prg) {
    if (err_out) *err_out = "clCreateProgramWithSource failed: " + cl_error_string(err);
    return nullptr;
  }
  err = cl.api.clBuildProgram(prg, 1, &cl.device, opts, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    size_t log_sz = 0;
    cl.api.clGetProgramBuildInfo(prg, cl.device, CL_PROGRAM_BUILD_LOG, 0, nullptr, &log_sz);
    std::string log(log_sz, '\0');
    if (log_sz > 0) {
      cl.api.clGetProgramBuildInfo(prg, cl.device, CL_PROGRAM_BUILD_LOG, log_sz, log.data(), nullptr);
    }
    if (err_out) *err_out = "clBuildProgram failed (" + cl_error_string(err) + "): " + log;
    cl.api.clReleaseProgram(prg);
    return nullptr;
  }
  return prg;
}

}  // namespace

bool ClPreprocessor::init(ClDeviceContext& cl, std::string* err_out) {
  destroy();
  cl_ = &cl;

  prg_transform_ = build_program(cl, kTransformKernelSrc, "", err_out);
  if (!prg_transform_) return false;

  char loadyuv_opts[256];
  std::snprintf(loadyuv_opts, sizeof(loadyuv_opts),
                "-cl-fast-relaxed-math -cl-denorms-are-zero -DTRANSFORMED_WIDTH=%d -DTRANSFORMED_HEIGHT=%d",
                kModelWidth, kModelHeight);
  prg_loadyuv_ = build_program(cl, kLoadYuvKernelSrc, loadyuv_opts, err_out);
  if (!prg_loadyuv_) return false;

  cl_int err = CL_SUCCESS;
  auto mk_krnl = [&](cl_program prg, const char* name) -> cl_kernel {
    cl_kernel k = cl.api.clCreateKernel(prg, name, &err);
    if (err != CL_SUCCESS || !k) {
      if (err_out) *err_out = std::string("clCreateKernel(") + name + ") failed: " + cl_error_string(err);
      return nullptr;
    }
    return k;
  };

  krnl_warp_planar_ = mk_krnl(prg_transform_, "warpPerspective");
  krnl_warp_strided_ = mk_krnl(prg_transform_, "warpPerspectiveStrided");
  krnl_unpack_warped_rgba_ = mk_krnl(prg_transform_, "unpackWarpedYuvRgba");
  krnl_unpack_warped_img2d_ = mk_krnl(prg_transform_, "unpackWarpedYuvImage2D");
  krnl_loadys_ = mk_krnl(prg_loadyuv_, "loadys");
  krnl_loaduv_ = mk_krnl(prg_loadyuv_, "loaduv");
  krnl_copy_ = mk_krnl(prg_loadyuv_, "copy");
  if (!krnl_warp_planar_ || !krnl_warp_strided_ || !krnl_unpack_warped_rgba_ ||
      !krnl_unpack_warped_img2d_ || !krnl_loadys_ || !krnl_loaduv_ || !krnl_copy_) {
    destroy();
    return false;
  }

  auto mk_buf = [&](size_t sz) -> cl_mem {
    cl_mem b = cl.api.clCreateBuffer(cl.context, CL_MEM_READ_WRITE, sz, nullptr, &err);
    if (err != CL_SUCCESS || !b) {
      if (err_out) *err_out = "clCreateBuffer failed: " + cl_error_string(err);
      return nullptr;
    }
    return b;
  };

  m_y_cl_ = mk_buf(9 * sizeof(float));
  m_uv_cl_ = mk_buf(9 * sizeof(float));
  y_cl_ = mk_buf(static_cast<size_t>(kModelWidth) * kModelHeight);
  u_cl_ = mk_buf(static_cast<size_t>(kModelWidth / 2) * (kModelHeight / 2));
  v_cl_ = mk_buf(static_cast<size_t>(kModelWidth / 2) * (kModelHeight / 2));
  if (!m_y_cl_ || !m_uv_cl_ || !y_cl_ || !u_cl_ || !v_cl_) {
    destroy();
    return false;
  }

  return true;
}

void ClPreprocessor::destroy() {
  if (!cl_) return;
  auto rel_m = [&](cl_mem& m) { if (m) { cl_->api.clReleaseMemObject(m); m = nullptr; } };
  auto rel_k = [&](cl_kernel& k) { if (k) { cl_->api.clReleaseKernel(k); k = nullptr; } };
  auto rel_p = [&](cl_program& p) { if (p) { cl_->api.clReleaseProgram(p); p = nullptr; } };
  rel_m(m_y_cl_);
  rel_m(m_uv_cl_);
  rel_m(y_cl_);
  rel_m(u_cl_);
  rel_m(v_cl_);
  rel_k(krnl_warp_planar_);
  rel_k(krnl_warp_strided_);
  rel_k(krnl_unpack_warped_rgba_);
  rel_k(krnl_unpack_warped_img2d_);
  rel_k(krnl_loadys_);
  rel_k(krnl_loaduv_);
  rel_k(krnl_copy_);
  rel_p(prg_transform_);
  rel_p(prg_loadyuv_);
  cl_ = nullptr;
}

bool ClPreprocessor::enqueue_yuv(cl_mem src_yuv_cl,
                                 const YuvBufferLayout& layout,
                                 const Mat3& projection,
                                 cl_mem target_input_imgs_cl,
                                 bool do_temporal_shift,
                                 std::string* err_out) {
  auto& api = cl_->api;
  cl_command_queue q = cl_->queue;

  m_y_host_ = projection;
  m_uv_host_ = transform_scale_buffer(projection, 0.5f);

  // Non-blocking writes from persistent member staging buffers on in-order queue
  cl_int err = api.clEnqueueWriteBuffer(q, m_y_cl_, CL_FALSE, 0, sizeof(m_y_host_.v), m_y_host_.v.data(), 0, nullptr, nullptr);
  if (err == CL_SUCCESS) {
    err = api.clEnqueueWriteBuffer(q, m_uv_cl_, CL_FALSE, 0, sizeof(m_uv_host_.v), m_uv_host_.v.data(), 0, nullptr, nullptr);
  }
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "enqueue_yuv matrix write failed: " + cl_error_string(err);
    return false;
  }

  const int zero = 0;
  const int out_y_w = kModelWidth;
  const int out_y_h = kModelHeight;
  const int out_uv_w = kModelWidth / 2;
  const int out_uv_h = kModelHeight / 2;

  const int in_y_w = layout.width;
  const int in_y_h = layout.height;
  const int in_uv_w = layout.width / 2;
  const int in_uv_h = layout.height / 2;

  // 1) Warp Y plane (always pixel_stride == 1)
  api.clSetKernelArg(krnl_warp_planar_, 0, sizeof(cl_mem), &src_yuv_cl);
  api.clSetKernelArg(krnl_warp_planar_, 1, sizeof(cl_int), &layout.y_stride);
  api.clSetKernelArg(krnl_warp_planar_, 2, sizeof(cl_int), &layout.y_offset);
  api.clSetKernelArg(krnl_warp_planar_, 3, sizeof(cl_int), &in_y_h);
  api.clSetKernelArg(krnl_warp_planar_, 4, sizeof(cl_int), &in_y_w);
  api.clSetKernelArg(krnl_warp_planar_, 5, sizeof(cl_mem), &y_cl_);
  api.clSetKernelArg(krnl_warp_planar_, 6, sizeof(cl_int), &out_y_w);
  api.clSetKernelArg(krnl_warp_planar_, 7, sizeof(cl_int), &zero);
  api.clSetKernelArg(krnl_warp_planar_, 8, sizeof(cl_int), &out_y_h);
  api.clSetKernelArg(krnl_warp_planar_, 9, sizeof(cl_int), &out_y_w);
  api.clSetKernelArg(krnl_warp_planar_, 10, sizeof(cl_mem), &m_y_cl_);

  const size_t work_y[2] = {static_cast<size_t>(out_y_w), static_cast<size_t>(out_y_h)};
  err = api.clEnqueueNDRangeKernel(q, krnl_warp_planar_, 2, nullptr, work_y, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "warp Y failed: " + cl_error_string(err);
    return false;
  }

  // 2) Warp U & V planes
  const size_t work_uv[2] = {static_cast<size_t>(out_uv_w), static_cast<size_t>(out_uv_h)};
  if (layout.uv_pixel_stride == 1) {
    api.clSetKernelArg(krnl_warp_planar_, 1, sizeof(cl_int), &layout.uv_stride);
    api.clSetKernelArg(krnl_warp_planar_, 2, sizeof(cl_int), &layout.u_offset);
    api.clSetKernelArg(krnl_warp_planar_, 3, sizeof(cl_int), &in_uv_h);
    api.clSetKernelArg(krnl_warp_planar_, 4, sizeof(cl_int), &in_uv_w);
    api.clSetKernelArg(krnl_warp_planar_, 5, sizeof(cl_mem), &u_cl_);
    api.clSetKernelArg(krnl_warp_planar_, 6, sizeof(cl_int), &out_uv_w);
    api.clSetKernelArg(krnl_warp_planar_, 7, sizeof(cl_int), &zero);
    api.clSetKernelArg(krnl_warp_planar_, 8, sizeof(cl_int), &out_uv_h);
    api.clSetKernelArg(krnl_warp_planar_, 9, sizeof(cl_int), &out_uv_w);
    api.clSetKernelArg(krnl_warp_planar_, 10, sizeof(cl_mem), &m_uv_cl_);
    err = api.clEnqueueNDRangeKernel(q, krnl_warp_planar_, 2, nullptr, work_uv, nullptr, 0, nullptr, nullptr);

    if (err == CL_SUCCESS) {
      api.clSetKernelArg(krnl_warp_planar_, 2, sizeof(cl_int), &layout.v_offset);
      api.clSetKernelArg(krnl_warp_planar_, 5, sizeof(cl_mem), &v_cl_);
      err = api.clEnqueueNDRangeKernel(q, krnl_warp_planar_, 2, nullptr, work_uv, nullptr, 0, nullptr, nullptr);
    }
  } else {
    api.clSetKernelArg(krnl_warp_strided_, 0, sizeof(cl_mem), &src_yuv_cl);
    api.clSetKernelArg(krnl_warp_strided_, 1, sizeof(cl_int), &layout.uv_stride);
    api.clSetKernelArg(krnl_warp_strided_, 2, sizeof(cl_int), &layout.u_offset);
    api.clSetKernelArg(krnl_warp_strided_, 3, sizeof(cl_int), &layout.uv_pixel_stride);
    api.clSetKernelArg(krnl_warp_strided_, 4, sizeof(cl_int), &in_uv_h);
    api.clSetKernelArg(krnl_warp_strided_, 5, sizeof(cl_int), &in_uv_w);
    api.clSetKernelArg(krnl_warp_strided_, 6, sizeof(cl_mem), &u_cl_);
    api.clSetKernelArg(krnl_warp_strided_, 7, sizeof(cl_int), &out_uv_w);
    api.clSetKernelArg(krnl_warp_strided_, 8, sizeof(cl_int), &zero);
    api.clSetKernelArg(krnl_warp_strided_, 9, sizeof(cl_int), &out_uv_h);
    api.clSetKernelArg(krnl_warp_strided_, 10, sizeof(cl_int), &out_uv_w);
    api.clSetKernelArg(krnl_warp_strided_, 11, sizeof(cl_mem), &m_uv_cl_);
    err = api.clEnqueueNDRangeKernel(q, krnl_warp_strided_, 2, nullptr, work_uv, nullptr, 0, nullptr, nullptr);

    if (err == CL_SUCCESS) {
      api.clSetKernelArg(krnl_warp_strided_, 2, sizeof(cl_int), &layout.v_offset);
      api.clSetKernelArg(krnl_warp_strided_, 6, sizeof(cl_mem), &v_cl_);
      err = api.clEnqueueNDRangeKernel(q, krnl_warp_strided_, 2, nullptr, work_uv, nullptr, 0, nullptr, nullptr);
    }
  }
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "warp UV failed: " + cl_error_string(err);
    return false;
  }

  // 3) Temporal shift + loadys + loaduv directly into Thneed input_imgs cl_mem
  cl_int out_off = 0;
  if (do_temporal_shift) {
    out_off = kModelFrameSize;
    api.clSetKernelArg(krnl_copy_, 0, sizeof(cl_mem), &target_input_imgs_cl);
    api.clSetKernelArg(krnl_copy_, 1, sizeof(cl_int), &out_off);
    const size_t copy_ws = static_cast<size_t>(out_off / 8);
    err = api.clEnqueueNDRangeKernel(q, krnl_copy_, 1, nullptr, &copy_ws, nullptr, 0, nullptr, nullptr);
    if (err != CL_SUCCESS) {
      if (err_out) *err_out = "loadyuv copy failed: " + cl_error_string(err);
      return false;
    }
  }

  const size_t loadys_ws = static_cast<size_t>((kModelWidth * kModelHeight) / 8);
  api.clSetKernelArg(krnl_loadys_, 0, sizeof(cl_mem), &y_cl_);
  api.clSetKernelArg(krnl_loadys_, 1, sizeof(cl_mem), &target_input_imgs_cl);
  api.clSetKernelArg(krnl_loadys_, 2, sizeof(cl_int), &out_off);
  err = api.clEnqueueNDRangeKernel(q, krnl_loadys_, 1, nullptr, &loadys_ws, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "loadys failed: " + cl_error_string(err);
    return false;
  }

  const size_t loaduv_ws = static_cast<size_t>(((kModelWidth / 2) * (kModelHeight / 2)) / 8);
  out_off += kModelWidth * kModelHeight;
  api.clSetKernelArg(krnl_loaduv_, 0, sizeof(cl_mem), &u_cl_);
  api.clSetKernelArg(krnl_loaduv_, 1, sizeof(cl_mem), &target_input_imgs_cl);
  api.clSetKernelArg(krnl_loaduv_, 2, sizeof(cl_int), &out_off);
  err = api.clEnqueueNDRangeKernel(q, krnl_loaduv_, 1, nullptr, &loaduv_ws, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "loaduv(U) failed: " + cl_error_string(err);
    return false;
  }

  out_off += (kModelWidth / 2) * (kModelHeight / 2);
  api.clSetKernelArg(krnl_loaduv_, 0, sizeof(cl_mem), &v_cl_);
  api.clSetKernelArg(krnl_loaduv_, 1, sizeof(cl_mem), &target_input_imgs_cl);
  api.clSetKernelArg(krnl_loaduv_, 2, sizeof(cl_int), &out_off);
  err = api.clEnqueueNDRangeKernel(q, krnl_loaduv_, 1, nullptr, &loaduv_ws, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "loaduv(V) failed: " + cl_error_string(err);
    return false;
  }

  return true;
}

bool ClPreprocessor::enqueue_loadyuv(cl_mem target_input_imgs_cl, bool do_temporal_shift, std::string* err_out) {
  auto& api = cl_->api;
  cl_command_queue q = cl_->queue;
  cl_int err = CL_SUCCESS;
  cl_int out_off = 0;
  if (do_temporal_shift) {
    out_off = kModelFrameSize;
    api.clSetKernelArg(krnl_copy_, 0, sizeof(cl_mem), &target_input_imgs_cl);
    api.clSetKernelArg(krnl_copy_, 1, sizeof(cl_int), &out_off);
    const size_t copy_ws = static_cast<size_t>(out_off / 8);
    err = api.clEnqueueNDRangeKernel(q, krnl_copy_, 1, nullptr, &copy_ws, nullptr, 0, nullptr, nullptr);
    if (err != CL_SUCCESS) {
      if (err_out) *err_out = "loadyuv copy failed: " + cl_error_string(err);
      return false;
    }
  }

  const size_t loadys_ws = static_cast<size_t>((kModelWidth * kModelHeight) / 8);
  api.clSetKernelArg(krnl_loadys_, 0, sizeof(cl_mem), &y_cl_);
  api.clSetKernelArg(krnl_loadys_, 1, sizeof(cl_mem), &target_input_imgs_cl);
  api.clSetKernelArg(krnl_loadys_, 2, sizeof(cl_int), &out_off);
  err = api.clEnqueueNDRangeKernel(q, krnl_loadys_, 1, nullptr, &loadys_ws, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "loadys failed: " + cl_error_string(err);
    return false;
  }

  const size_t loaduv_ws = static_cast<size_t>(((kModelWidth / 2) * (kModelHeight / 2)) / 8);
  out_off += kModelWidth * kModelHeight;
  api.clSetKernelArg(krnl_loaduv_, 0, sizeof(cl_mem), &u_cl_);
  api.clSetKernelArg(krnl_loaduv_, 1, sizeof(cl_mem), &target_input_imgs_cl);
  api.clSetKernelArg(krnl_loaduv_, 2, sizeof(cl_int), &out_off);
  err = api.clEnqueueNDRangeKernel(q, krnl_loaduv_, 1, nullptr, &loaduv_ws, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "loaduv(U) failed: " + cl_error_string(err);
    return false;
  }

  out_off += (kModelWidth / 2) * (kModelHeight / 2);
  api.clSetKernelArg(krnl_loaduv_, 0, sizeof(cl_mem), &v_cl_);
  api.clSetKernelArg(krnl_loaduv_, 1, sizeof(cl_mem), &target_input_imgs_cl);
  api.clSetKernelArg(krnl_loaduv_, 2, sizeof(cl_int), &out_off);
  err = api.clEnqueueNDRangeKernel(q, krnl_loaduv_, 1, nullptr, &loaduv_ws, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "loaduv(V) failed: " + cl_error_string(err);
    return false;
  }
  return true;
}

bool ClPreprocessor::enqueue_warped_yuv_rgba(cl_mem warped_rgba_512x256_cl,
                                             int row_stride_bytes,
                                             cl_mem target_input_imgs_cl,
                                             bool do_temporal_shift,
                                             std::string* err_out) {
  auto& api = cl_->api;
  cl_command_queue q = cl_->queue;

  const int w = kModelWidth;
  const int h = kModelHeight;
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 0, sizeof(cl_mem), &warped_rgba_512x256_cl);
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 1, sizeof(cl_int), &row_stride_bytes);
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 2, sizeof(cl_mem), &y_cl_);
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 3, sizeof(cl_mem), &u_cl_);
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 4, sizeof(cl_mem), &v_cl_);
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 5, sizeof(cl_int), &w);
  api.clSetKernelArg(krnl_unpack_warped_rgba_, 6, sizeof(cl_int), &h);

  const size_t work_unpack[2] = {static_cast<size_t>(w), static_cast<size_t>(h)};
  cl_int err = api.clEnqueueNDRangeKernel(q, krnl_unpack_warped_rgba_, 2, nullptr, work_unpack, nullptr, 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "unpackWarpedYuvRgba failed: " + cl_error_string(err);
    return false;
  }
  return enqueue_loadyuv(target_input_imgs_cl, do_temporal_shift, err_out);
}

bool ClPreprocessor::enqueue_warped_yuv_egl_image(cl_mem warped_egl_image2d_cl,
                                                  cl_mem target_input_imgs_cl,
                                                  bool do_temporal_shift,
                                                  std::string* err_out) {
  auto& api = cl_->api;
  cl_command_queue q = cl_->queue;
  cl_int err = CL_SUCCESS;

  if (api.clEnqueueAcquireEGLObjectsKHR) {
    err = api.clEnqueueAcquireEGLObjectsKHR(q, 1, &warped_egl_image2d_cl, 0, nullptr, nullptr);
    if (err != CL_SUCCESS) {
      if (err_out) *err_out = "clEnqueueAcquireEGLObjectsKHR failed: " + cl_error_string(err);
      return false;
    }
  }

  const int w = kModelWidth;
  const int h = kModelHeight;
  api.clSetKernelArg(krnl_unpack_warped_img2d_, 0, sizeof(cl_mem), &warped_egl_image2d_cl);
  api.clSetKernelArg(krnl_unpack_warped_img2d_, 1, sizeof(cl_mem), &y_cl_);
  api.clSetKernelArg(krnl_unpack_warped_img2d_, 2, sizeof(cl_mem), &u_cl_);
  api.clSetKernelArg(krnl_unpack_warped_img2d_, 3, sizeof(cl_mem), &v_cl_);
  api.clSetKernelArg(krnl_unpack_warped_img2d_, 4, sizeof(cl_int), &w);
  api.clSetKernelArg(krnl_unpack_warped_img2d_, 5, sizeof(cl_int), &h);

  const size_t work_unpack[2] = {static_cast<size_t>(w), static_cast<size_t>(h)};
  err = api.clEnqueueNDRangeKernel(q, krnl_unpack_warped_img2d_, 2, nullptr, work_unpack, nullptr, 0, nullptr, nullptr);

  if (api.clEnqueueReleaseEGLObjectsKHR) {
    api.clEnqueueReleaseEGLObjectsKHR(q, 1, &warped_egl_image2d_cl, 0, nullptr, nullptr);
  }

  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "unpackWarpedYuvImage2D failed: " + cl_error_string(err);
    return false;
  }
  return enqueue_loadyuv(target_input_imgs_cl, do_temporal_shift, err_out);
}

}  // namespace lp
